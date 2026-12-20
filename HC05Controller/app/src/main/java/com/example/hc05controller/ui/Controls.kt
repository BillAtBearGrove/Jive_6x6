package com.example.hc05controller.ui

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.gestures.waitForUpOrCancellation
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.rotate
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlin.math.roundToInt

private const val KNOB_FRACTION = 0.28f

/**
 * XY joystick. Reports x, y in -1..1 (y positive = up) while touched, and (0, 0) when released
 * or when the touch is interrupted for any reason.
 */
@Composable
fun Joystick(
    modifier: Modifier = Modifier,
    enabled: Boolean = true,
    lockedText: String? = null,
    /** Knob position set from outside (e.g. an arrow button held), x/y -1..1 with y up; null = none. */
    heldPosition: Offset? = null,
    onMove: (x: Float, y: Float) -> Unit,
) {
    val currentOnMove by rememberUpdatedState(onMove)
    val currentEnabled by rememberUpdatedState(enabled)
    // Normalised knob position from touch, screen orientation (y down), each axis -1..1
    var norm by remember { mutableStateOf(Offset.Zero) }
    var touching by remember { mutableStateOf(false) }
    val accent = if (enabled) MaterialTheme.colorScheme.primary else Color.Gray
    LaunchedEffect(enabled) {
        if (!enabled) norm = Offset.Zero
    }
    // What the knob shows: the finger while touching, otherwise a held arrow button's position.
    val shown = if (enabled && !touching && heldPosition != null) {
        Offset(heldPosition.x, -heldPosition.y)
    } else {
        norm
    }

    Box(modifier, contentAlignment = Alignment.Center) {
        Canvas(
            Modifier
                .fillMaxSize()
                .pointerInput(Unit) {
                    fun update(pos: Offset) {
                        if (!currentEnabled) {
                            // Locked (stopped / not connected): knob stays centred.
                            norm = Offset.Zero
                            currentOnMove(0f, 0f)
                            return
                        }
                        val radius = size.width / 2f
                        val maxR = radius * (1f - KNOB_FRACTION)
                        val center = Offset(size.width / 2f, size.height / 2f)
                        var d = pos - center
                        val len = d.getDistance()
                        if (len > maxR && len > 0f) d *= (maxR / len)
                        norm = if (maxR > 0f) Offset(d.x / maxR, d.y / maxR) else Offset.Zero
                        currentOnMove(norm.x, -norm.y)
                    }
                    awaitEachGesture {
                        val down = awaitFirstDown()
                        down.consume()
                        val id = down.id
                        touching = true
                        try {
                            update(down.position)
                            while (true) {
                                val event = awaitPointerEvent()
                                val change = event.changes.firstOrNull { it.id == id } ?: break
                                if (!change.pressed) {
                                    change.consume()
                                    break
                                }
                                update(change.position)
                                change.consume()
                            }
                        } finally {
                            // Runs on release AND if the gesture is cancelled (app paused, etc.)
                            touching = false
                            norm = Offset.Zero
                            currentOnMove(0f, 0f)
                        }
                    }
                }
        ) {
            val radius = size.minDimension / 2f
            val maxR = radius * (1f - KNOB_FRACTION)
            val stroke = 2.dp.toPx()

            drawCircle(Color.Black.copy(alpha = if (enabled) 0.40f else 0.55f), radius)
            drawCircle(Color.White.copy(alpha = 0.55f), radius - stroke / 2, style = Stroke(stroke))
            drawCircle(Color.White.copy(alpha = 0.15f), maxR, style = Stroke(1.dp.toPx()))
            drawLine(Color.White.copy(alpha = 0.15f), center - Offset(maxR, 0f), center + Offset(maxR, 0f), 1.dp.toPx())
            drawLine(Color.White.copy(alpha = 0.15f), center - Offset(0f, maxR), center + Offset(0f, maxR), 1.dp.toPx())

            val knobCenter = center + Offset(shown.x * maxR, shown.y * maxR)
            val knobR = radius * KNOB_FRACTION
            drawCircle(accent.copy(alpha = 0.30f), knobR * 1.25f, knobCenter)
            drawCircle(accent, knobR, knobCenter)
            drawCircle(Color.White.copy(alpha = 0.35f), knobR * 0.45f, knobCenter - Offset(knobR * 0.2f, knobR * 0.2f))
        }

        if (!enabled && lockedText != null) {
            Text(
                text = lockedText,
                color = Color.White,
                fontWeight = FontWeight.Bold,
                fontSize = 16.sp,
                modifier = Modifier
                    .clip(RoundedCornerShape(8.dp))
                    .background(Color.Black.copy(alpha = 0.65f))
                    .padding(horizontal = 10.dp, vertical = 6.dp),
            )
        }

        Text(
            text = "X ${(shown.x * 100).roundToInt()}%   Y ${(-shown.y * 100).roundToInt()}%",
            color = Color.White.copy(alpha = 0.8f),
            fontFamily = FontFamily.Monospace,
            fontSize = 12.sp,
            modifier = Modifier
                .align(Alignment.BottomCenter)
                .padding(bottom = 2.dp)
                .clip(RoundedCornerShape(6.dp))
                .background(Color.Black.copy(alpha = 0.5f))
                .padding(horizontal = 6.dp, vertical = 2.dp),
        )
    }
}

/**
 * Touch button: onPress(true) on touch down, onPress(false) on release, slide-off or interruption.
 * [lit] keeps it highlighted (used for toggle buttons that are on).
 */
@Composable
fun HoldButton(
    label: String,
    modifier: Modifier = Modifier,
    lit: Boolean = false,
    /** "" = show [label]; "left", "right", "up" or "down" = show an arrow. */
    icon: String = "",
    onPress: (Boolean) -> Unit,
) {
    val currentOnPress by rememberUpdatedState(onPress)
    var pressed by remember { mutableStateOf(false) }
    val accent = MaterialTheme.colorScheme.primary
    val shape = RoundedCornerShape(18.dp)
    val highlighted = pressed || lit

    Box(
        modifier
            .clip(shape)
            .background(
                when {
                    pressed -> accent
                    lit -> accent.copy(alpha = 0.75f)
                    else -> Color.Black.copy(alpha = 0.45f)
                }
            )
            .border(2.dp, accent.copy(alpha = if (highlighted) 1f else 0.6f), shape)
            .pointerInput(Unit) {
                awaitEachGesture {
                    val down = awaitFirstDown()
                    down.consume()
                    pressed = true
                    currentOnPress(true)
                    try {
                        waitForUpOrCancellation()?.consume()
                    } finally {
                        pressed = false
                        currentOnPress(false)
                    }
                }
            },
        contentAlignment = Alignment.Center,
    ) {
        val contentColor = if (highlighted) Color.Black else Color.White
        if (icon.isNotEmpty()) {
            ArrowGlyph(direction = icon, color = contentColor, modifier = Modifier.fillMaxSize(0.6f))
        } else {
            Text(
                text = label,
                color = contentColor,
                fontWeight = FontWeight.Bold,
                fontSize = 20.sp,
                maxLines = 1,
            )
        }
    }
}

/** A bold arrow pointing "left", "right", "up" or "down", as large as fits. */
@Composable
private fun ArrowGlyph(direction: String, color: Color, modifier: Modifier = Modifier) {
    Canvas(modifier) {
        val degrees = when (direction) {
            "right" -> 0f
            "down" -> 90f
            "left" -> 180f
            else -> -90f // up
        }
        rotate(degrees) {
            // Drawn pointing right, then rotated around the centre.
            val w = size.minDimension
            val total = w * 0.9f
            val shaftH = w * 0.2f
            val headLen = w * 0.42f
            val headH = w * 0.7f
            val left = center.x - total / 2
            val right = center.x + total / 2
            val neck = right - headLen
            val cy = center.y
            val path = Path().apply {
                moveTo(left, cy - shaftH / 2)
                lineTo(neck, cy - shaftH / 2)
                lineTo(neck, cy - headH / 2)
                lineTo(right, cy)
                lineTo(neck, cy + headH / 2)
                lineTo(neck, cy + shaftH / 2)
                lineTo(left, cy + shaftH / 2)
                close()
            }
            drawPath(path, color)
        }
    }
}

/** What the big button above the controls does right now. */
enum class MainAction { CONNECT, CONNECTING, START, STOP, DISCONNECT }

/**
 * The big Connect / START / STOP button.
 * STOP fires on touch down so it reacts as fast as possible; everything else fires on release,
 * so brushing against it doesn't start anything.
 */
@Composable
fun MainActionButton(
    action: MainAction,
    label: String,
    modifier: Modifier = Modifier,
    onClick: () -> Unit,
) {
    val currentOnClick by rememberUpdatedState(onClick)
    val currentAction by rememberUpdatedState(action)
    var pressed by remember { mutableStateOf(false) }
    val shape = RoundedCornerShape(18.dp)
    val base = when (action) {
        MainAction.CONNECT -> Color(0xFF1E88E5)    // blue
        MainAction.CONNECTING -> Color(0xFFFFA000) // amber
        MainAction.START -> Color(0xFF2E7D32)      // green
        MainAction.STOP -> Color(0xFFD32F2F)       // red
        MainAction.DISCONNECT -> Color(0xFF546E7A) // grey
    }
    Box(
        modifier
            .clip(shape)
            .background(if (pressed) base.copy(alpha = 0.6f) else base)
            .border(2.dp, Color.White.copy(alpha = 0.8f), shape)
            .pointerInput(Unit) {
                awaitEachGesture {
                    val down = awaitFirstDown()
                    down.consume()
                    pressed = true
                    val firedOnDown = currentAction == MainAction.STOP
                    if (firedOnDown) currentOnClick()
                    try {
                        val up = waitForUpOrCancellation()
                        if (up != null) {
                            up.consume()
                            if (!firedOnDown) currentOnClick()
                        }
                    } finally {
                        pressed = false
                    }
                }
            },
        contentAlignment = Alignment.Center,
    ) {
        Text(label, color = Color.White, fontWeight = FontWeight.ExtraBold, fontSize = 22.sp, maxLines = 1)
    }
}
