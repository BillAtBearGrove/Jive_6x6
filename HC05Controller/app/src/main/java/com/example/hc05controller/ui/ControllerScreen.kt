package com.example.hc05controller.ui

import android.Manifest
import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.content.Intent
import android.content.res.Configuration
import android.content.pm.PackageManager
import android.os.Build
import android.provider.Settings
import android.view.HapticFeedbackConstants
import android.widget.Toast
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.PickVisualMediaRequest
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.WindowInsets
import androidx.compose.foundation.layout.displayCutout
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.layout.safeDrawing
import androidx.compose.foundation.layout.windowInsetsPadding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.rememberLazyListState
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Close
import androidx.compose.material.icons.filled.Delete
import androidx.compose.material.icons.filled.Settings
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Slider
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.platform.LocalConfiguration
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.window.Dialog
import androidx.compose.ui.window.DialogProperties
import androidx.core.content.ContextCompat
import com.example.hc05controller.ConnState
import com.example.hc05controller.ControllerConfig
import com.example.hc05controller.ControllerViewModel
import com.example.hc05controller.ImageSlot
import com.example.hc05controller.SliderConfig
import com.example.hc05controller.safeName
import kotlin.math.roundToInt

private val PanelBg = Color.Black.copy(alpha = 0.45f)
private val PanelShape = RoundedCornerShape(14.dp)

@Composable
fun ControllerScreen(vm: ControllerViewModel, onExit: () -> Unit) {
    val context = LocalContext.current
    val haptic = LocalHapticFeedback.current
    val state by vm.connState.collectAsState()
    val cfg = vm.config

    var showPicker by remember { mutableStateOf(false) }
    var showSettings by remember { mutableStateOf(false) }
    var showConfigEditor by remember { mutableStateOf(false) }
    var showCloseDialog by remember { mutableStateOf(false) }
    var closeHasChanges by remember { mutableStateOf(false) }

    val toast: (String) -> Unit = { Toast.makeText(context, it, Toast.LENGTH_SHORT).show() }

    // The receiver can buzz the phone (feedback.hapticMessage, default "H")
    LaunchedEffect(Unit) {
        vm.haptics.collect { haptic.performHapticFeedback(HapticFeedbackType.LongPress) }
    }

    // ---- Connect flow: permission -> Bluetooth on -> pick paired device ----
    val enableBt = rememberLauncherForActivityResult(ActivityResultContracts.StartActivityForResult()) {
        if (vm.adapter?.isEnabled == true) showPicker = true
    }

    fun startConnectFlow() {
        val adapter = vm.adapter
        when {
            adapter == null -> toast("This device has no Bluetooth")
            !adapter.isEnabled -> enableBt.launch(Intent(BluetoothAdapter.ACTION_REQUEST_ENABLE))
            else -> showPicker = true
        }
    }

    val permission = rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) { granted ->
        if (granted) startConnectFlow() else toast("Bluetooth permission is needed to connect")
    }

    val onConnectClick: () -> Unit = {
        val needsPermission = Build.VERSION.SDK_INT >= 31 &&
            ContextCompat.checkSelfPermission(context, Manifest.permission.BLUETOOTH_CONNECT) !=
            PackageManager.PERMISSION_GRANTED
        if (needsPermission) permission.launch(Manifest.permission.BLUETOOTH_CONNECT) else startConnectFlow()
    }

    // ---- Big Connect / START / STOP button ----
    val mainAction = when {
        state is ConnState.Connecting -> MainAction.CONNECTING
        state !is ConnState.Connected -> MainAction.CONNECT
        !cfg.stopButton -> MainAction.DISCONNECT
        !cfg.stopLatch || vm.running -> MainAction.STOP
        else -> MainAction.START
    }
    val mainLabel = when (mainAction) {
        MainAction.CONNECT -> "Connect"
        MainAction.CONNECTING -> "Connecting…"
        MainAction.START -> cfg.startButtonLabel
        MainAction.STOP -> cfg.stopButtonLabel
        MainAction.DISCONNECT -> "Disconnect"
    }
    val onMainAction: () -> Unit = {
        when (mainAction) {
            MainAction.CONNECT -> onConnectClick()
            MainAction.CONNECTING, MainAction.DISCONNECT -> vm.disconnect()
            MainAction.START -> vm.start()
            MainAction.STOP -> {
                haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                vm.stop()
            }
        }
    }
    // Joystick is locked (centred) unless running; with the latch off it's always live.
    val joystickEnabled = !cfg.stopLatch || vm.running
    val joystickLockedText = if (state is ConnState.Connected) "Press ${cfg.startButtonLabel}" else "Not connected"

    // ---- Pickers: pictures and config files ----
    val pickBackground = rememberLauncherForActivityResult(ActivityResultContracts.PickVisualMedia()) { uri ->
        if (uri != null) vm.setImage(ImageSlot.BACKGROUND, uri)
    }
    val pickPicture = rememberLauncherForActivityResult(ActivityResultContracts.PickVisualMedia()) { uri ->
        if (uri != null) vm.setImage(ImageSlot.PICTURE, uri)
    }
    val imageOnly = PickVisualMediaRequest(ActivityResultContracts.PickVisualMedia.ImageOnly)

    val importConfig = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) vm.importConfig(uri, toast)
    }
    val exportConfig = rememberLauncherForActivityResult(ActivityResultContracts.CreateDocument("application/json")) { uri ->
        if (uri != null) vm.exportConfig(uri, toast)
    }

    // ---- Layout ----
    Box(
        Modifier
            .fillMaxSize()
            .background(Brush.verticalGradient(listOf(Color(0xFF0F1923), Color(0xFF1C2B3A))))
    ) {
        vm.background?.let { bg ->
            Image(
                bitmap = bg,
                contentDescription = null,
                contentScale = ContentScale.Crop,
                modifier = Modifier.fillMaxSize(),
            )
            Box(Modifier.fillMaxSize().background(Color.Black.copy(alpha = 0.35f)))
        }

        Column(
            Modifier
                .fillMaxSize()
                .windowInsetsPadding(WindowInsets.displayCutout)
                .padding(12.dp)
        ) {
            TopBar(
                title = cfg.title,
                state = state,
                onDisconnect = { vm.disconnect() },
                onClear = vm::clearLog,
                onSettings = { showSettings = true },
                onClose = {
                    closeHasChanges = vm.hasUnsavedChanges()
                    showCloseDialog = true
                },
            )
            Spacer(Modifier.size(10.dp))
            BoxWithConstraints(Modifier.fillMaxWidth().weight(1f)) {
                val portrait = maxHeight > maxWidth
                val hasControls = true // always: the Connect/START/STOP button lives there
                val joystickOn = cfg.joystick.enabled
                if (portrait) {
                    // Portrait: messages on top, joystick in the middle, STOP/buttons/sliders at the bottom.
                    // The joystick gets the biggest square that fits while leaving the other panels their
                    // minimum height; any space left over is split evenly between messages and controls.
                    val gap = 10.dp
                    val buttonsPerRow = cfg.buttons.size.coerceIn(1, 4)
                    val controlsMin = if (hasControls) controlsMinHeight(cfg, buttonsPerRow) else 0.dp
                    val sections = 1 + (if (joystickOn) 1 else 0) + (if (hasControls) 1 else 0)
                    val gaps = gap * (sections - 1)
                    val joySide = if (joystickOn) {
                        minOf(maxWidth, maxHeight - gaps - FEEDBACK_MIN - controlsMin).coerceAtLeast(0.dp)
                    } else {
                        0.dp
                    }
                    // 1.dp of slack avoids rounding pushing the last panel off the bottom edge.
                    val extra = (maxHeight - gaps - FEEDBACK_MIN - controlsMin - joySide - 1.dp).coerceAtLeast(0.dp)
                    val share = if (hasControls) extra / 2 else extra

                    Column(Modifier.fillMaxSize(), verticalArrangement = Arrangement.spacedBy(gap)) {
                        FeedbackPanel(
                            vm = vm,
                            modifier = Modifier.fillMaxWidth().height(FEEDBACK_MIN + share),
                            pictureBeside = true,
                        )
                        if (joystickOn) {
                            Box(Modifier.fillMaxWidth().height(joySide), contentAlignment = Alignment.Center) {
                                Joystick(
                                Modifier.size(joySide),
                                enabled = joystickEnabled,
                                lockedText = joystickLockedText,
                                heldPosition = vm.heldJoystick?.let { Offset(it.first, it.second) },
                                onMove = vm::setJoystick,
                            )
                            }
                        }
                        if (hasControls) {
                            ControlsPanel(
                                vm = vm,
                                buttonsPerRow = buttonsPerRow,
                                mainAction = mainAction,
                                mainLabel = mainLabel,
                                onMainAction = onMainAction,
                                modifier = Modifier.fillMaxWidth().height(controlsMin + share),
                            )
                        }
                    }
                } else {
                    // Landscape: messages | joystick | buttons. The joystick is as tall as the space allows
                    // (keeping a minimum width for the side panels), and the side panels share the rest.
                    val gap = 12.dp
                    val sidePanels = 1 + (if (hasControls) 1 else 0)
                    val joySide = if (joystickOn) {
                        minOf(maxHeight, maxWidth - (SIDE_PANEL_MIN + gap) * sidePanels).coerceAtLeast(0.dp)
                    } else {
                        0.dp
                    }
                    Row(
                        Modifier.fillMaxSize(),
                        horizontalArrangement = Arrangement.spacedBy(gap),
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        FeedbackPanel(vm = vm, modifier = Modifier.weight(1f).fillMaxHeight())
                        if (joystickOn) {
                            Joystick(
                                Modifier.size(joySide),
                                enabled = joystickEnabled,
                                lockedText = joystickLockedText,
                                heldPosition = vm.heldJoystick?.let { Offset(it.first, it.second) },
                                onMove = vm::setJoystick,
                            )
                        }
                        if (hasControls) {
                            ControlsPanel(
                                vm = vm,
                                buttonsPerRow = 2,
                                mainAction = mainAction,
                                mainLabel = mainLabel,
                                onMainAction = onMainAction,
                                modifier = Modifier.weight(1f).fillMaxHeight(),
                            )
                        }
                    }
                }
            }
        }

        if (showPicker) {
            val devices = remember { vm.pairedDevices() }
            DevicePickerDialog(
                devices = devices,
                onPick = {
                    showPicker = false
                    vm.connect(it)
                },
                onOpenSettings = {
                    showPicker = false
                    context.startActivity(Intent(Settings.ACTION_BLUETOOTH_SETTINGS))
                },
                onDismiss = { showPicker = false },
            )
        }

        if (showSettings) {
            SettingsDialog(
                hasBackground = vm.background != null,
                hasPicture = vm.picture != null,
                onPickBackground = { pickBackground.launch(imageOnly) },
                onClearBackground = { vm.setImage(ImageSlot.BACKGROUND, null) },
                onPickPicture = { pickPicture.launch(imageOnly) },
                onClearPicture = { vm.setImage(ImageSlot.PICTURE, null) },
                onEditConfig = {
                    showSettings = false
                    showConfigEditor = true
                },
                onImportConfig = { importConfig.launch(arrayOf("*/*")) },
                onExportConfig = { exportConfig.launch("controller-config.json") },
                onResetConfig = {
                    vm.resetConfig()
                    toast("Config reset to default")
                },
                onDismiss = { showSettings = false },
            )
        }

        if (showCloseDialog) {
            CloseDialog(
                hasChanges = closeHasChanges,
                onClose = { save ->
                    showCloseDialog = false
                    vm.closeApp(save, onExit)
                },
                onCancel = { showCloseDialog = false },
            )
        }

        if (showConfigEditor) {
            ConfigEditorDialog(
                initial = vm.configJson,
                onSave = { text ->
                    val error = vm.applyConfig(text)
                    if (error == null) toast("Config saved")
                    error
                },
                onDismiss = { showConfigEditor = false },
            )
        }
    }
}

// Smallest sizes the panels next to the joystick are allowed to shrink to.
private val FEEDBACK_MIN = 100.dp
private val SIDE_PANEL_MIN = 150.dp
private val BUTTON_ROW_MIN = 56.dp
private val STOP_HEIGHT = 56.dp
private val SLIDER_HEIGHT = 80.dp
private val CONTROLS_GAP = 10.dp

/** Height the controls panel needs at minimum (STOP + button rows + sliders). */
private fun controlsMinHeight(cfg: ControllerConfig, buttonsPerRow: Int): Dp {
    val rows = if (cfg.buttons.isEmpty()) 0 else (cfg.buttons.size + buttonsPerRow - 1) / buttonsPerRow
    var height = 0.dp
    var items = 0
    // The Connect/START/STOP button is always there.
    height += STOP_HEIGHT
    items++
    if (rows > 0) {
        height += BUTTON_ROW_MIN * rows + CONTROLS_GAP * (rows - 1)
        items++
    }
    height += SLIDER_HEIGHT * cfg.sliders.size
    items += cfg.sliders.size
    if (items > 1) height += CONTROLS_GAP * (items - 1)
    return height
}

/** Connect/START/STOP, then buttons (in rows of [buttonsPerRow]), then sliders. */
@Composable
private fun ControlsPanel(
    vm: ControllerViewModel,
    buttonsPerRow: Int,
    mainAction: MainAction,
    mainLabel: String,
    onMainAction: () -> Unit,
    modifier: Modifier,
) {
    val cfg = vm.config
    val view = LocalView.current

    Column(modifier, verticalArrangement = Arrangement.spacedBy(CONTROLS_GAP)) {
        MainActionButton(
            action = mainAction,
            label = mainLabel,
            modifier = Modifier.fillMaxWidth().height(STOP_HEIGHT),
            onClick = onMainAction,
        )

        if (cfg.buttons.isNotEmpty()) {
            Column(
                Modifier.fillMaxWidth().weight(1f),
                verticalArrangement = Arrangement.spacedBy(10.dp),
            ) {
                cfg.buttons.indices.chunked(buttonsPerRow).forEach { rowIdx ->
                    Row(
                        Modifier.fillMaxWidth().weight(1f),
                        horizontalArrangement = Arrangement.spacedBy(10.dp),
                    ) {
                        rowIdx.forEach { i ->
                            HoldButton(
                                label = cfg.buttons[i].label,
                                icon = cfg.buttons[i].icon,
                                lit = vm.toggles.getOrNull(i) == true,
                                modifier = Modifier.weight(1f).fillMaxHeight(),
                            ) { pressed ->
                                if (pressed) view.performHapticFeedback(HapticFeedbackConstants.VIRTUAL_KEY)
                                vm.button(i, pressed)
                            }
                        }
                        repeat(buttonsPerRow - rowIdx.size) { Spacer(Modifier.weight(1f)) }
                    }
                }
            }
        } else {
            Spacer(Modifier.weight(1f))
        }

        cfg.sliders.forEachIndexed { i, s ->
            SliderPanel(
                config = s,
                value = vm.sliderValues.getOrNull(i) ?: s.initial.toFloat(),
                onChange = { vm.setSlider(i, it) },
            )
        }
    }
}

@Composable
private fun TopBar(
    title: String,
    state: ConnState,
    onDisconnect: () -> Unit,
    onClear: () -> Unit,
    onSettings: () -> Unit,
    onClose: () -> Unit,
) {
    val (dot, text) = when (state) {
        is ConnState.Connected -> Color(0xFF66BB6A) to "Connected · ${state.name}"
        is ConnState.Connecting -> Color(0xFFFFCA28) to "Connecting to ${state.name}…"
        is ConnState.Failed -> Color(0xFFEF5350) to state.message
        ConnState.Disconnected -> Color.Gray to "Not connected"
    }
    Row(
        Modifier
            .fillMaxWidth()
            .clip(PanelShape)
            .background(PanelBg)
            .padding(start = 14.dp, end = 4.dp, top = 4.dp, bottom = 4.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        // Narrow (portrait) screens don't have room for the title next to the status and buttons.
        val showTitle = title.isNotBlank() &&
            LocalConfiguration.current.orientation != Configuration.ORIENTATION_PORTRAIT
        if (showTitle) {
            Text(
                title,
                color = Color.White,
                fontWeight = FontWeight.Bold,
                maxLines = 1,
                overflow = TextOverflow.Ellipsis,
                modifier = Modifier.widthIn(max = 160.dp),
            )
            Spacer(Modifier.width(14.dp))
        }
        Box(Modifier.size(12.dp).clip(CircleShape).background(dot))
        Spacer(Modifier.width(8.dp))
        Text(
            text,
            color = Color.White.copy(alpha = 0.85f),
            maxLines = 1,
            overflow = TextOverflow.Ellipsis,
            modifier = Modifier.weight(1f),
        )
        // Connect lives on the big button now; Disconnect stays up here.
        if (state is ConnState.Connected || state is ConnState.Connecting) {
            OutlinedButton(onClick = onDisconnect) { Text("Disconnect") }
        }
        IconButton(onClick = onClear) {
            Icon(Icons.Filled.Delete, contentDescription = "Clear messages", tint = Color.White)
        }
        IconButton(onClick = onSettings) {
            Icon(Icons.Filled.Settings, contentDescription = "Settings", tint = Color.White)
        }
        IconButton(onClick = onClose) {
            Icon(Icons.Filled.Close, contentDescription = "Close app", tint = Color.White)
        }
    }
}

@Composable
private fun CloseDialog(
    hasChanges: Boolean,
    onClose: (save: Boolean) -> Unit,
    onCancel: () -> Unit,
) {
    AlertDialog(
        onDismissRequest = onCancel,
        title = { Text("Close app?") },
        text = {
            Text(
                if (hasChanges) {
                    "You changed the config or pictures since the app was opened. " +
                        "Keep those changes or go back to how they were?\n\n" +
                        "Closing sends the stop message and disconnects."
                } else {
                    "Closing sends the stop message and disconnects."
                }
            )
        },
        confirmButton = {
            if (hasChanges) {
                Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
                    TextButton(onClick = { onClose(false) }) { Text("Discard & close") }
                    Button(onClick = { onClose(true) }) { Text("Save & close") }
                }
            } else {
                Button(onClick = { onClose(true) }) { Text("Close") }
            }
        },
        dismissButton = { TextButton(onClick = onCancel) { Text("Cancel") } },
    )
}

@Composable
private fun SliderPanel(config: SliderConfig, value: Float, onChange: (Float) -> Unit) {
    Column(
        Modifier
            .fillMaxWidth()
            .clip(PanelShape)
            .background(PanelBg)
            .padding(horizontal = 14.dp, vertical = 4.dp)
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text(config.label, color = Color.White.copy(alpha = 0.8f), fontSize = 13.sp)
            Spacer(Modifier.weight(1f))
            Text(
                "${value.roundToInt()}",
                color = Color.White,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold,
            )
        }
        Slider(
            value = value,
            onValueChange = onChange,
            valueRange = config.min.toFloat()..config.max.toFloat(),
        )
    }
}

@Composable
private fun FeedbackPanel(vm: ControllerViewModel, modifier: Modifier, pictureBeside: Boolean = false) {
    val pic = vm.picture
    if (pictureBeside && pic != null) {
        // Portrait: picture on the left at full panel height, messages to its right.
        // Its width follows its shape, capped at 40% of the panel; past that it's cropped evenly
        // from the left and right.
        BoxWithConstraints(modifier) {
            val aspect = pic.width.toFloat() / pic.height.coerceAtLeast(1)
            val picWidth = minOf(maxHeight * aspect, maxWidth * 0.4f)
            Row(Modifier.fillMaxSize(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Image(
                    bitmap = pic,
                    contentDescription = null,
                    contentScale = ContentScale.Crop,
                    modifier = Modifier.width(picWidth).fillMaxHeight().clip(PanelShape),
                )
                Column(
                    Modifier.weight(1f).fillMaxHeight(),
                    verticalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    TelemetryTiles(vm)
                    MessageLog(vm, Modifier.fillMaxWidth().weight(1f))
                }
            }
        }
    } else {
        // Landscape (or no picture): picture on top, then value tiles, then the log.
        Column(modifier, verticalArrangement = Arrangement.spacedBy(8.dp)) {
            if (pic != null) {
                Image(
                    bitmap = pic,
                    contentDescription = null,
                    contentScale = ContentScale.Fit,
                    modifier = Modifier.fillMaxWidth().weight(1f).clip(PanelShape),
                )
            }
            TelemetryTiles(vm)
            MessageLog(vm, Modifier.fillMaxWidth().weight(1f))
        }
    }
}

/** Value tiles from "<valuePrefix>,label,value" lines, 3 per row. */
@Composable
private fun TelemetryTiles(vm: ControllerViewModel) {
    vm.telemetry.toList().chunked(3).forEach { rowItems ->
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            rowItems.forEach { (label, value) ->
                Column(
                    Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(10.dp))
                        .background(PanelBg)
                        .padding(horizontal = 8.dp, vertical = 4.dp)
                ) {
                    Text(label, color = Color.White.copy(alpha = 0.65f), fontSize = 11.sp, maxLines = 1)
                    Text(
                        value,
                        color = Color.White,
                        fontSize = 17.sp,
                        fontWeight = FontWeight.Bold,
                        fontFamily = FontFamily.Monospace,
                        maxLines = 1,
                        overflow = TextOverflow.Ellipsis,
                    )
                }
            }
            repeat(3 - rowItems.size) { Spacer(Modifier.weight(1f)) }
        }
    }
}

/** Scrolling message log; jumps to the newest line. */
@Composable
private fun MessageLog(vm: ControllerViewModel, modifier: Modifier) {
    val listState = rememberLazyListState()
    LaunchedEffect(vm.log.size) {
        if (vm.log.isNotEmpty()) listState.scrollToItem(vm.log.size - 1)
    }
    Box(
        modifier
            .clip(PanelShape)
            .background(Color.Black.copy(alpha = 0.55f))
            .padding(10.dp)
    ) {
        if (vm.log.isEmpty()) {
            Text(
                "Messages from the device appear here",
                color = Color.White.copy(alpha = 0.45f),
                fontSize = 13.sp,
            )
        }
        LazyColumn(state = listState, modifier = Modifier.fillMaxSize()) {
            items(vm.log.size) { i ->
                Text(
                    vm.log[i],
                    color = Color(0xFFB9F6CA),
                    fontFamily = FontFamily.Monospace,
                    fontSize = 13.sp,
                )
            }
        }
    }
}

@SuppressLint("MissingPermission")
@Composable
private fun DevicePickerDialog(
    devices: List<BluetoothDevice>,
    onPick: (BluetoothDevice) -> Unit,
    onOpenSettings: () -> Unit,
    onDismiss: () -> Unit,
) {
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("Choose your device") },
        text = {
            if (devices.isEmpty()) {
                Text(
                    "No paired devices yet. Pair the HC-05 in Bluetooth settings first " +
                        "(default PIN is 1234 or 0000), then come back and tap Connect."
                )
            } else {
                LazyColumn(Modifier.heightIn(max = 240.dp)) {
                    items(devices.size) { i ->
                        val d = devices[i]
                        Column(
                            Modifier
                                .fillMaxWidth()
                                .clickable { onPick(d) }
                                .padding(vertical = 10.dp)
                        ) {
                            Text(d.safeName(), fontWeight = FontWeight.Bold)
                            Text(d.address, fontSize = 12.sp, color = Color.Gray)
                        }
                    }
                }
            }
        },
        confirmButton = { TextButton(onClick = onOpenSettings) { Text("Pair new device…") } },
        dismissButton = { TextButton(onClick = onDismiss) { Text("Cancel") } },
    )
}

@Composable
private fun SettingsDialog(
    hasBackground: Boolean,
    hasPicture: Boolean,
    onPickBackground: () -> Unit,
    onClearBackground: () -> Unit,
    onPickPicture: () -> Unit,
    onClearPicture: () -> Unit,
    onEditConfig: () -> Unit,
    onImportConfig: () -> Unit,
    onExportConfig: () -> Unit,
    onResetConfig: () -> Unit,
    onDismiss: () -> Unit,
) {
    var confirmReset by remember { mutableStateOf(false) }

    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("Settings") },
        text = {
            Column(
                Modifier.verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(8.dp),
            ) {
                Text("Controller config", fontWeight = FontWeight.Bold)
                Text(
                    "Labels, buttons, sliders, message formats, rates and stop behaviour all come from a " +
                        "JSON config (.json file). Changes apply right away; the ✕ button lets you keep " +
                        "or discard them when you close.",
                    fontSize = 13.sp,
                )
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    OutlinedButton(onClick = onEditConfig) { Text("Edit config") }
                    OutlinedButton(onClick = onImportConfig) { Text("Import config") }
                    OutlinedButton(onClick = onExportConfig) { Text("Export config") }
                }
                if (confirmReset) {
                    Row(verticalAlignment = Alignment.CenterVertically) {
                        Text("Replace current config with the default?", fontSize = 13.sp, modifier = Modifier.weight(1f))
                        TextButton(onClick = { confirmReset = false }) { Text("No") }
                        TextButton(onClick = {
                            confirmReset = false
                            onResetConfig()
                        }) { Text("Reset") }
                    }
                } else {
                    TextButton(onClick = { confirmReset = true }) { Text("Reset to default…") }
                }

                Text("Pictures (JPG, PNG, etc.)", fontWeight = FontWeight.Bold)
                Row(verticalAlignment = Alignment.CenterVertically) {
                    OutlinedButton(onClick = onPickBackground) {
                        Text(if (hasBackground) "Change background" else "Set background")
                    }
                    if (hasBackground) TextButton(onClick = onClearBackground) { Text("Remove") }
                }
                Row(verticalAlignment = Alignment.CenterVertically) {
                    OutlinedButton(onClick = onPickPicture) {
                        Text(if (hasPicture) "Change center picture" else "Set center picture")
                    }
                    if (hasPicture) TextButton(onClick = onClearPicture) { Text("Remove") }
                }
            }
        },
        confirmButton = { TextButton(onClick = onDismiss) { Text("Done") } },
    )
}

/** Full-screen JSON editor. [onSave] returns null on success or an error message to show. */
@Composable
private fun ConfigEditorDialog(
    initial: String,
    onSave: (String) -> String?,
    onDismiss: () -> Unit,
) {
    var text by remember { mutableStateOf(initial) }
    var error by remember { mutableStateOf<String?>(null) }

    Dialog(
        onDismissRequest = onDismiss,
        // decorFitsSystemWindows = false lets the editor see the keyboard's size, and
        // safeDrawing padding then shrinks the editor to the space above the keyboard
        // (and clear of the status/navigation bars and camera cutout).
        properties = DialogProperties(usePlatformDefaultWidth = false, decorFitsSystemWindows = false),
    ) {
        Surface(Modifier.fillMaxSize(), color = Color(0xFF111A22)) {
            Column(
                Modifier
                    .fillMaxSize()
                    .windowInsetsPadding(WindowInsets.safeDrawing)
                    .padding(horizontal = 12.dp, vertical = 6.dp)
            ) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Text(
                        "Controller config (JSON)",
                        color = Color.White,
                        fontWeight = FontWeight.Bold,
                        modifier = Modifier.weight(1f),
                    )
                    TextButton(onClick = onDismiss) { Text("Cancel") }
                    Button(onClick = {
                        error = onSave(text)
                        if (error == null) onDismiss()
                    }) { Text("Save") }
                }
                error?.let {
                    Text(it, color = Color(0xFFEF5350), fontSize = 13.sp, modifier = Modifier.padding(vertical = 4.dp))
                }
                OutlinedTextField(
                    value = text,
                    onValueChange = {
                        text = it
                        error = null
                    },
                    textStyle = TextStyle(fontFamily = FontFamily.Monospace, fontSize = 13.sp, color = Color.White),
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Ascii),
                    modifier = Modifier.fillMaxWidth().weight(1f),
                )
            }
        }
    }
}
