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
import androidx.compose.ui.graphics.drawscope.Stroke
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
    onMove: (x: Float, y: Float) -> Unit,
) {
    val currentOnMove by rememberUpdatedState(onMove)
    // Normalised knob position, screen orientation (y down), each axis -1..1
    var norm by remember { mutableStateOf(Offset.Zero) }
    val accent = MaterialTheme.colorScheme.primary

    Box(modifier, contentAlignment = Alignment.Center) {
        Canvas(
            Modifier
                .fillMaxSize()
                .pointerInput(Unit) {
                    fun update(pos: Offset) {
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
                            norm = Offset.Zero
                            currentOnMove(0f, 0f)
                        }
                    }
                }
        ) {
            val radius = size.minDimension / 2f
            val maxR = radius * (1f - KNOB_FRACTION)
            val stroke = 2.dp.toPx()

            drawCircle(Color.Black.copy(alpha = 0.40f), radius)
            drawCircle(Color.White.copy(alpha = 0.55f), radius - stroke / 2, style = Stroke(stroke))
            drawCircle(Color.White.copy(alpha = 0.15f), maxR, style = Stroke(1.dp.toPx()))
            drawLine(Color.White.copy(alpha = 0.15f), center - Offset(maxR, 0f), center + Offset(maxR, 0f), 1.dp.toPx())
            drawLine(Color.White.copy(alpha = 0.15f), center - Offset(0f, maxR), center + Offset(0f, maxR), 1.dp.toPx())

            val knobCenter = center + Offset(norm.x * maxR, norm.y * maxR)
            val knobR = radius * KNOB_FRACTION
            drawCircle(accent.copy(alpha = 0.30f), knobR * 1.25f, knobCenter)
            drawCircle(accent, knobR, knobCenter)
            drawCircle(Color.White.copy(alpha = 0.35f), knobR * 0.45f, knobCenter - Offset(knobR * 0.2f, knobR * 0.2f))
        }

        Text(
            text = "X ${(norm.x * 100).roundToInt()}%   Y ${(-norm.y * 100).roundToInt()}%",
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
        Text(
            text = label,
            color = if (highlighted) Color.Black else Color.White,
            fontWeight = FontWeight.Bold,
            fontSize = 20.sp,
            maxLines = 1,
        )
    }
}

/** Fires on touch down (not release) so it reacts as fast as possible. */
@Composable
fun StopButton(
    label: String,
    modifier: Modifier = Modifier,
    onStop: () -> Unit,
) {
    val currentOnStop by rememberUpdatedState(onStop)
    var pressed by remember { mutableStateOf(false) }
    val shape = RoundedCornerShape(18.dp)
    Box(
        modifier
            .clip(shape)
            .background(if (pressed) Color(0xFFFF8A80) else Color(0xFFD32F2F))
            .border(2.dp, Color.White.copy(alpha = 0.8f), shape)
            .pointerInput(Unit) {
                awaitEachGesture {
                    val down = awaitFirstDown()
                    down.consume()
                    pressed = true
                    currentOnStop()
                    try {
                        waitForUpOrCancellation()?.consume()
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
