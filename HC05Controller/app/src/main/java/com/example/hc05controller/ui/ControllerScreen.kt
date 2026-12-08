package com.example.hc05controller.ui

import android.Manifest
import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.content.Intent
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
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.window.Dialog
import androidx.compose.ui.window.DialogProperties
import androidx.core.content.ContextCompat
import com.example.hc05controller.ConnState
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
    val view = LocalView.current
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
                onConnect = onConnectClick,
                onDisconnect = { vm.disconnect() },
                onClear = vm::clearLog,
                onSettings = { showSettings = true },
                onClose = {
                    closeHasChanges = vm.hasUnsavedChanges()
                    showCloseDialog = true
                },
            )
            Spacer(Modifier.size(10.dp))
            Row(
                Modifier.fillMaxWidth().weight(1f),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                if (cfg.joystick.enabled) {
                    BoxWithConstraints(
                        Modifier.weight(1f).fillMaxHeight(),
                        contentAlignment = Alignment.Center,
                    ) {
                        val side = if (maxWidth < maxHeight) maxWidth else maxHeight
                        Joystick(Modifier.size(side * 0.95f), onMove = vm::setJoystick)
                    }
                }

                FeedbackPanel(
                    vm = vm,
                    modifier = Modifier.weight(1.1f).fillMaxHeight().padding(horizontal = 12.dp),
                )

                if (cfg.buttons.isNotEmpty() || cfg.sliders.isNotEmpty() || cfg.stopButton) {
                    Column(
                        Modifier.weight(1f).fillMaxHeight(),
                        verticalArrangement = Arrangement.spacedBy(10.dp),
                    ) {
                        if (cfg.buttons.isNotEmpty()) {
                            Column(
                                Modifier.fillMaxWidth().weight(1f),
                                verticalArrangement = Arrangement.spacedBy(10.dp),
                            ) {
                                cfg.buttons.indices.chunked(2).forEach { rowIdx ->
                                    Row(
                                        Modifier.fillMaxWidth().weight(1f),
                                        horizontalArrangement = Arrangement.spacedBy(10.dp),
                                    ) {
                                        rowIdx.forEach { i ->
                                            HoldButton(
                                                label = cfg.buttons[i].label,
                                                lit = vm.toggles.getOrNull(i) == true,
                                                modifier = Modifier.weight(1f).fillMaxHeight(),
                                            ) { pressed ->
                                                if (pressed) view.performHapticFeedback(HapticFeedbackConstants.VIRTUAL_KEY)
                                                vm.button(i, pressed)
                                            }
                                        }
                                        if (rowIdx.size == 1) Spacer(Modifier.weight(1f))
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

                        if (cfg.stopButton) {
                            StopButton(
                                label = cfg.stopButtonLabel,
                                modifier = Modifier.fillMaxWidth().height(56.dp),
                            ) {
                                haptic.performHapticFeedback(HapticFeedbackType.LongPress)
                                vm.stop()
                            }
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

@Composable
private fun TopBar(
    title: String,
    state: ConnState,
    onConnect: () -> Unit,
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
        if (title.isNotBlank()) {
            Text(title, color = Color.White, fontWeight = FontWeight.Bold, maxLines = 1)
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
        if (state is ConnState.Connected || state is ConnState.Connecting) {
            OutlinedButton(onClick = onDisconnect) { Text("Disconnect") }
        } else {
            Button(onClick = onConnect) { Text("Connect") }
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
private fun FeedbackPanel(vm: ControllerViewModel, modifier: Modifier) {
    Column(modifier, verticalArrangement = Arrangement.spacedBy(8.dp)) {
        vm.picture?.let { pic ->
            Image(
                bitmap = pic,
                contentDescription = null,
                contentScale = ContentScale.Fit,
                modifier = Modifier.fillMaxWidth().weight(1f).clip(PanelShape),
            )
        }

        // Value tiles from "<valuePrefix>,label,value" lines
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

        // Message log
        val listState = rememberLazyListState()
        LaunchedEffect(vm.log.size) {
            if (vm.log.isNotEmpty()) listState.scrollToItem(vm.log.size - 1)
        }
        Box(
            Modifier
                .fillMaxWidth()
                .weight(1f)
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
        properties = DialogProperties(usePlatformDefaultWidth = false),
    ) {
        Surface(Modifier.fillMaxSize(), color = Color(0xFF111A22)) {
            Column(Modifier.padding(12.dp)) {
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
