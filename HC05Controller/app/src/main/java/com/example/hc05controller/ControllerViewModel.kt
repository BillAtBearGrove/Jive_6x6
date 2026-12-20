package com.example.hc05controller

import android.annotation.SuppressLint
import android.app.Application
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothManager
import android.content.Context
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.ImageDecoder
import android.net.Uri
import android.os.Build
import android.os.SystemClock
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.asImageBitmap
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import java.io.File
import java.util.concurrent.ConcurrentHashMap
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.roundToInt

enum class ImageSlot(val fileName: String) {
    BACKGROUND("background.img"),
    PICTURE("picture.img"),
}

/**
 * All message formats, labels, rates and safety behaviour come from [ControllerConfig]
 * (JSON, editable in the app). See README.md for the keys.
 */
class ControllerViewModel(app: Application) : AndroidViewModel(app) {

    val adapter: BluetoothAdapter? = app.getSystemService(BluetoothManager::class.java)?.adapter
    private val client = SppClient(adapter)
    val connState: StateFlow<ConnState> = client.state

    private val prefs = app.getSharedPreferences("settings", Context.MODE_PRIVATE)

    /**
     * This edition's built-in config: res/raw/default_config.json. The generic edition's is in
     * src/main/res/raw, the JusSlakin' edition's in src/jusslakin/res/raw (which overrides it).
     */
    private val defaultJson: String = try {
        val text = app.resources.openRawResource(R.raw.default_config).bufferedReader().use { it.readText() }
        ControllerConfig.parse(text) // make sure it's valid
        text
    } catch (e: Exception) {
        ControllerConfig.DEFAULT_JSON
    }

    var configJson: String by mutableStateOf(ControllerConfig.DEFAULT_JSON)
        private set
    var config: ControllerConfig by mutableStateOf(ControllerConfig.parse(ControllerConfig.DEFAULT_JSON))
        private set

    // Changes apply (and are stored) immediately, so nothing is lost if the app is killed.
    // The close button can then keep them ("save") or roll back to how things were at app start
    // or at the last save ("discard").
    /** Config as of app start or the last save-and-close. */
    private var savedConfigJson: String = ControllerConfig.DEFAULT_JSON

    /** Pictures changed this session: slot -> whether an original existed (copied to a .bak file). */
    private val pictureBackups = ConcurrentHashMap<ImageSlot, Boolean>()

    /** Current slider positions, one per configured slider. */
    val sliderValues = mutableStateListOf<Float>()

    /** On/off state of toggle buttons (unused for momentary buttons). */
    val toggles = mutableStateListOf<Boolean>()

    var background by mutableStateOf<ImageBitmap?>(null)
        private set
    var picture by mutableStateOf<ImageBitmap?>(null)
        private set

    /**
     * Run/stop latch (when stopButton.latch is on). The joystick only drives while running.
     * Always false after connecting, disconnecting, a dropped link, the app being interrupted,
     * or a config change, so motion never resumes without pressing START.
     */
    var running by mutableStateOf(false)
        private set

    /**
     * Joystick position (x, y in -1..1, up/right positive) set by a held joystick button
     * (e.g. an arrow), or null. While set it replaces the on-screen joystick input.
     */
    var heldJoystick by mutableStateOf<Pair<Float, Float>?>(null)
        private set
    private var heldButton = -1

    val log = mutableStateListOf<String>()
    val telemetry = mutableStateListOf<Pair<String, String>>()

    private val _haptics = MutableSharedFlow<Unit>(extraBufferCapacity = 8)
    val haptics: SharedFlow<Unit> = _haptics.asSharedFlow()

    // Raw joystick input, -1..1, y positive = up. Written from the UI thread, read by the send loop.
    @Volatile private var joyX = 0f
    @Volatile private var joyY = 0f

    init {
        val saved = prefs.getString(KEY_CONFIG, null)
        if (saved == null || applyConfig(saved, persist = false) != null) {
            applyConfig(defaultJson, persist = false)
        }
        savedConfigJson = configJson

        viewModelScope.launch { client.lines.collect { handleLine(it) } }

        viewModelScope.launch {
            connState.collect { s ->
                running = false
                releaseHeldJoystick()
                when (s) {
                    is ConnState.Connected -> {
                        telemetry.clear()
                        addLog("● Connected to ${s.name}")
                        // Re-sync toggle buttons so the receiver matches what the screen shows.
                        config.buttons.forEachIndexed { i, b ->
                            if (b.toggle) sendLine(if (toggles.getOrNull(i) == true) b.press else b.release)
                        }
                    }
                    is ConnState.Failed -> addLog("✕ ${s.message}")
                    else -> Unit
                }
            }
        }

        viewModelScope.launch { sendLoop() }

        viewModelScope.launch {
            // Backups left over from a session that ended without using the close button are stale.
            withContext(Dispatchers.IO) { ImageSlot.entries.forEach { backupFor(it).delete() } }
            background = withContext(Dispatchers.IO) { decode(fileFor(ImageSlot.BACKGROUND)) }
            picture = withContext(Dispatchers.IO) { decode(fileFor(ImageSlot.PICTURE), trimSides = true) }
        }
    }

    // ---- Sending ---------------------------------------------------------------------------

    /**
     * Sends joystick and slider changes at most every sendIntervalMs. The joystick is also
     * re-sent every keepAliveMs even if unchanged (or keepAliveMessage is sent instead, if set),
     * so the receiver can treat silence as a lost link.
     */
    private suspend fun sendLoop() {
        var lastCfg: ControllerConfig? = null
        var lastJx = Int.MIN_VALUE
        var lastJy = Int.MIN_VALUE
        var lastSliders = IntArray(0)
        var lastKeepAlive = 0L

        while (true) {
            val cfg = config
            if (!client.isConnected || cfg !== lastCfg) {
                // Forces everything to be re-sent on (re)connect or after a config change.
                lastCfg = cfg
                lastJx = Int.MIN_VALUE
                lastJy = Int.MIN_VALUE
                lastSliders = IntArray(cfg.sliders.size) { Int.MIN_VALUE }
                lastKeepAlive = 0L
            }

            if (client.isConnected) {
                val now = SystemClock.elapsedRealtime()
                val keepAliveDue = cfg.keepAliveMs > 0 && now - lastKeepAlive >= cfg.keepAliveMs
                val joystickIsKeepAlive = cfg.keepAliveMessage.isEmpty()

                if (cfg.joystick.enabled) {
                    val locked = cfg.stopLatch && !running
                    val (jx, jy) = if (locked) 0 to 0 else shapedJoystick(cfg)
                    if (jx != lastJx || jy != lastJy || (keepAliveDue && joystickIsKeepAlive)) {
                        sendLine(cfg.joystick.format.replace("{x}", jx.toString()).replace("{y}", jy.toString()))
                        lastJx = jx
                        lastJy = jy
                        if (joystickIsKeepAlive) lastKeepAlive = now
                    }
                }
                if (keepAliveDue && !joystickIsKeepAlive) {
                    sendLine(cfg.keepAliveMessage)
                    lastKeepAlive = now
                }

                cfg.sliders.forEachIndexed { i, s ->
                    val v = sliderValues.getOrNull(i)?.roundToInt() ?: return@forEachIndexed
                    if (v != lastSliders[i]) {
                        sendLine(s.format.replace("{v}", v.toString()))
                        lastSliders[i] = v
                    }
                }
            }
            delay(cfg.sendIntervalMs)
        }
    }

    /** Applies radial dead zone, rescales the rest to full range, inverts if configured. */
    private fun shapedJoystick(cfg: ControllerConfig): Pair<Int, Int> {
        val j = cfg.joystick
        // A held joystick button (arrow) wins over the on-screen joystick.
        val held = heldJoystick
        var x = held?.first ?: joyX
        var y = held?.second ?: joyY
        val mag = hypot(x, y)
        if (mag <= j.deadzone || mag == 0f) return 0 to 0
        val scale = ((mag - j.deadzone) / (1f - j.deadzone)).coerceAtMost(1f) / mag
        x *= scale
        y *= scale
        if (j.invertX) x = -x
        if (j.invertY) y = -y
        // Speed sliders scale what's sent; the joystick on screen still shows full travel.
        val speed = speedFactor(cfg)
        return (x * speed * j.range).roundToInt() to (y * speed * j.range).roundToInt()
    }

    /** Product of all "speed" sliders as fractions (value / max); 1 if there are none. */
    private fun speedFactor(cfg: ControllerConfig): Float {
        var f = 1f
        cfg.sliders.forEachIndexed { i, s ->
            if (s.isSpeed) {
                val v = (sliderValues.getOrNull(i) ?: s.initial.toFloat()).roundToInt()
                f *= (v.toFloat() / s.max).coerceIn(0f, 1f)
            }
        }
        return f
    }

    private fun sendLine(msg: String) {
        if (msg.isNotEmpty()) client.send(msg + config.lineEnding)
    }

    // ---- Bluetooth -------------------------------------------------------------------------

    @SuppressLint("MissingPermission")
    fun pairedDevices(): List<BluetoothDevice> =
        try {
            adapter?.bondedDevices?.toList().orEmpty()
                .sortedByDescending { it.safeName().contains("HC", ignoreCase = true) }
        } catch (e: SecurityException) {
            emptyList()
        }

    fun connect(device: BluetoothDevice) = client.connect(device)

    /** Disconnects, sending the stop message first. */
    fun disconnect(reason: String = "Disconnected") {
        val wasActive = connState.value.let { it is ConnState.Connected || it is ConnState.Connecting }
        joyX = 0f
        joyY = 0f
        val stop = config.stopMessage
        client.disconnect(if (stop.isEmpty()) null else stop + config.lineEnding)
        if (wasActive) addLog("○ $reason")
    }

    // ---- Controls --------------------------------------------------------------------------

    /** x, y in -1..1, y positive = up. */
    fun setJoystick(x: Float, y: Float) {
        joyX = x
        joyY = y
    }

    fun button(index: Int, pressed: Boolean) {
        val b = config.buttons.getOrNull(index) ?: return
        if (b.drivesJoystick) {
            // Hold-to-move: acts exactly like pushing the joystick to (x, y).
            if (pressed) {
                heldButton = index
                heldJoystick = (b.joystickX!! / 100f) to (b.joystickY!! / 100f)
            } else if (heldButton == index) {
                heldButton = -1
                heldJoystick = null
            }
            return
        }
        if (b.toggle) {
            if (!pressed) return
            val on = !(toggles.getOrNull(index) ?: false)
            if (index < toggles.size) toggles[index] = on
            sendLine(if (on) b.press else b.release)
        } else {
            sendLine(if (pressed) b.press else b.release)
        }
    }

    fun setSlider(index: Int, value: Float) {
        if (index < sliderValues.size) sliderValues[index] = value
    }

    private fun releaseHeldJoystick() {
        heldButton = -1
        heldJoystick = null
    }

    /** STOP: lock the joystick at center and send the stop message right away. */
    fun stop() {
        joyX = 0f
        joyY = 0f
        releaseHeldJoystick()
        val wasRunning = running
        running = false
        sendLine(config.stopMessage)
        if (wasRunning && config.stopLatch) addLog("■ Stopped")
    }

    /** START: unlock the joystick (and send the start message, if one is set). */
    fun start() {
        if (!client.isConnected) return
        joyX = 0f
        joyY = 0f
        running = true
        sendLine(config.startMessage)
        addLog("▶ Started")
    }

    /** Activity paused (dialog, notification shade, app switch): stop motion. */
    fun onAppPaused() {
        joyX = 0f
        joyY = 0f
        releaseHeldJoystick()
        running = false
        if (client.isConnected) sendLine(config.stopMessage)
    }

    /** Activity no longer visible (home, screen off). */
    fun onAppStopped() {
        if (config.disconnectInBackground) disconnect("Disconnected (app left the screen)")
    }

    fun clearLog() {
        log.clear()
        telemetry.clear()
    }

    // ---- Config ----------------------------------------------------------------------------

    /** Returns null on success, or an error message (and keeps the current config). */
    fun applyConfig(text: String, persist: Boolean = true): String? {
        val cfg = try {
            ControllerConfig.parse(text)
        } catch (e: IllegalArgumentException) {
            return e.message ?: "Invalid config"
        }
        config = cfg
        configJson = text
        running = false
        heldButton = -1
        heldJoystick = null
        sliderValues.clear()
        sliderValues.addAll(cfg.sliders.map { it.initial.toFloat() })
        toggles.clear()
        toggles.addAll(List(cfg.buttons.size) { false })
        if (persist) prefs.edit().putString(KEY_CONFIG, text).apply()
        return null
    }

    fun resetConfig() {
        applyConfig(defaultJson)
    }

    fun importConfig(uri: Uri, done: (String) -> Unit) {
        val resolver = getApplication<Application>().contentResolver
        viewModelScope.launch {
            val text = withContext(Dispatchers.IO) {
                try {
                    resolver.openInputStream(uri)?.bufferedReader()?.use { it.readText() }
                } catch (e: Exception) {
                    null
                }
            }
            if (text == null) {
                done("Couldn't read that file")
            } else {
                val error = applyConfig(text)
                done(if (error == null) "Config loaded" else "Config not loaded: $error")
            }
        }
    }

    fun exportConfig(uri: Uri, done: (String) -> Unit) {
        val resolver = getApplication<Application>().contentResolver
        val text = configJson
        viewModelScope.launch {
            val ok = withContext(Dispatchers.IO) {
                try {
                    resolver.openOutputStream(uri)?.use { it.write(text.toByteArray()) } != null
                } catch (e: Exception) {
                    false
                }
            }
            done(if (ok) "Config exported" else "Export failed")
        }
    }

    // ---- Pictures --------------------------------------------------------------------------

    /** Copies the picked image into app storage (so it survives restarts) and loads it. Null removes it. */
    fun setImage(slot: ImageSlot, uri: Uri?) {
        val app = getApplication<Application>()
        viewModelScope.launch {
            val file = fileFor(slot)
            val bmp = withContext(Dispatchers.IO) {
                backupOriginal(slot, file)
                if (uri == null) {
                    file.delete()
                    null
                } else {
                    try {
                        app.contentResolver.openInputStream(uri)?.use { input ->
                            file.outputStream().use { input.copyTo(it) }
                        }
                        decode(file, trimSides = slot == ImageSlot.PICTURE)
                    } catch (e: Exception) {
                        null
                    }
                }
            }
            when (slot) {
                ImageSlot.BACKGROUND -> background = bmp
                ImageSlot.PICTURE -> picture = bmp
            }
        }
    }

    private fun fileFor(slot: ImageSlot) = File(getApplication<Application>().filesDir, slot.fileName)

    private fun backupFor(slot: ImageSlot) = File(getApplication<Application>().filesDir, slot.fileName + ".bak")

    /** Before the first change to a picture this session, keep a copy of the original. */
    private fun backupOriginal(slot: ImageSlot, file: File) {
        if (pictureBackups.containsKey(slot)) return
        val existed = file.exists()
        if (existed) {
            try {
                file.copyTo(backupFor(slot), overwrite = true)
            } catch (e: Exception) {
                // Without a backup, discard can't restore this picture; keep going anyway.
            }
        }
        pictureBackups[slot] = existed
    }

    // ---- Save / discard on close ----------------------------------------------------------

    /** True if the config or pictures changed since app start (or the last save-and-close). */
    fun hasUnsavedChanges(): Boolean = configJson != savedConfigJson || pictureBackups.isNotEmpty()

    /**
     * Close button: stops and disconnects first, then keeps or rolls back this session's
     * config/picture changes, then calls [onDone] (which closes the screen).
     */
    fun closeApp(save: Boolean, onDone: () -> Unit) {
        disconnect("Closed")
        viewModelScope.launch {
            if (save) commitChanges() else discardChanges()
            onDone()
        }
    }

    private suspend fun commitChanges() {
        savedConfigJson = configJson
        withContext(Dispatchers.IO) {
            pictureBackups.keys.forEach { backupFor(it).delete() }
            pictureBackups.clear()
        }
    }

    private suspend fun discardChanges() {
        if (configJson != savedConfigJson) applyConfig(savedConfigJson)
        withContext(Dispatchers.IO) {
            for ((slot, existed) in pictureBackups) {
                val file = fileFor(slot)
                val bak = backupFor(slot)
                try {
                    if (existed) {
                        if (bak.exists()) bak.copyTo(file, overwrite = true)
                    } else {
                        file.delete()
                    }
                } catch (e: Exception) {
                    // best effort
                }
                bak.delete()
            }
            pictureBackups.clear()
        }
        background = withContext(Dispatchers.IO) { decode(fileFor(ImageSlot.BACKGROUND)) }
        picture = withContext(Dispatchers.IO) { decode(fileFor(ImageSlot.PICTURE), trimSides = true) }
    }

    /**
     * Loads an image scaled down to at most [maxDim] px. With [trimSides], blank (white or
     * transparent) columns are cut off the left and right edges, used for the center picture/logo.
     */
    private fun decode(file: File, trimSides: Boolean = false, maxDim: Int = 1600): ImageBitmap? {
        if (!file.exists()) return null
        return try {
            val bmp: Bitmap? = if (Build.VERSION.SDK_INT >= 28) {
                // ImageDecoder also applies the photo's EXIF rotation.
                ImageDecoder.decodeBitmap(ImageDecoder.createSource(file)) { decoder, info, _ ->
                    var sample = 1
                    while (max(info.size.width, info.size.height) / sample > maxDim) sample *= 2
                    decoder.setTargetSampleSize(sample)
                    // Pixels must be readable to trim; hardware bitmaps can't be read.
                    if (trimSides) decoder.allocator = ImageDecoder.ALLOCATOR_SOFTWARE
                }
            } else {
                val bounds = BitmapFactory.Options().apply { inJustDecodeBounds = true }
                BitmapFactory.decodeFile(file.path, bounds)
                var sample = 1
                while (max(bounds.outWidth, bounds.outHeight) / sample > maxDim) sample *= 2
                BitmapFactory.decodeFile(file.path, BitmapFactory.Options().apply { inSampleSize = sample })
            }
            val result = if (bmp != null && trimSides) trimSideWhitespace(bmp) else bmp
            result?.asImageBitmap()
        } catch (t: Throwable) {
            null
        }
    }

    /** Removes columns on the left and right edges that are entirely white or transparent. */
    private fun trimSideWhitespace(src: Bitmap): Bitmap {
        val w = src.width
        val h = src.height
        if (w < 4 || h < 1) return src
        val px = IntArray(w * h)
        src.getPixels(px, 0, w, 0, 0, w, h)

        fun blank(c: Int): Boolean {
            if ((c ushr 24) < 16) return true // (almost) transparent
            val r = (c shr 16) and 0xFF
            val g = (c shr 8) and 0xFF
            val b = c and 0xFF
            return r > 235 && g > 235 && b > 235 // (almost) white
        }

        fun columnBlank(x: Int): Boolean {
            for (y in 0 until h) if (!blank(px[y * w + x])) return false
            return true
        }

        var left = 0
        while (left < w - 1 && columnBlank(left)) left++
        var right = w - 1
        while (right > left && columnBlank(right)) right--
        val newWidth = right - left + 1
        if (newWidth == w || newWidth < 4) return src // nothing to trim, or the picture is all blank
        return Bitmap.createBitmap(src, left, 0, newWidth, h)
    }

    // ---- Incoming --------------------------------------------------------------------------

    private fun handleLine(raw: String) {
        val line = raw.trim()
        val cfg = config
        val valuePrefix = cfg.valuePrefix + ","
        when {
            line.isEmpty() -> Unit
            cfg.runningMessage.isNotEmpty() && line == cfg.runningMessage -> {
                if (client.isConnected) running = true
            }
            cfg.stoppedMessage.isNotEmpty() && line == cfg.stoppedMessage -> {
                joyX = 0f
                joyY = 0f
                running = false
            }
            cfg.hapticMessage.isNotEmpty() && line == cfg.hapticMessage -> _haptics.tryEmit(Unit)
            cfg.valuePrefix.isNotEmpty() && line.startsWith(valuePrefix) -> {
                val parts = line.removePrefix(valuePrefix).split(",", limit = 2)
                if (parts.size == 2) {
                    val label = parts[0].trim()
                    val value = parts[1].trim()
                    val idx = telemetry.indexOfFirst { it.first == label }
                    if (idx >= 0) {
                        if (telemetry[idx].second != value) telemetry[idx] = label to value
                    } else if (telemetry.size < MAX_TILES) {
                        telemetry.add(label to value)
                    }
                } else {
                    addLog("← $line")
                }
            }
            else -> addLog("← $line")
        }
    }

    private fun addLog(s: String) {
        log.add(s)
        while (log.size > MAX_LOG) log.removeAt(0)
    }

    override fun onCleared() {
        disconnect()
    }

    companion object {
        private const val KEY_CONFIG = "config_json"
        private const val MAX_LOG = 100
        private const val MAX_TILES = 9
    }
}
