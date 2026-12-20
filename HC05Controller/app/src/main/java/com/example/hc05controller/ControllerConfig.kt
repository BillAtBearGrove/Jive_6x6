package com.example.hc05controller

import org.json.JSONArray
import org.json.JSONException
import org.json.JSONObject

data class JoystickConfig(
    val enabled: Boolean,
    /** Message template; {x} and {y} are replaced with values in -range..range. */
    val format: String,
    val range: Int,
    /** Radial dead zone as a fraction of full travel (0..0.9). */
    val deadzone: Float,
    val invertX: Boolean,
    val invertY: Boolean,
)

data class ButtonConfig(
    val label: String,
    /** false = momentary (press/release), true = toggle (press alternates on/off). */
    val toggle: Boolean,
    val press: String,
    val release: String,
    /** "" = show the label; "left", "right", "up" or "down" = show an arrow instead. */
    val icon: String = "",
    /**
     * Joystick buttons ("action": "joystick"): while held they move the app's joystick to this
     * position (-100..100 each, up/right positive) instead of sending press/release messages.
     * Null for normal buttons.
     */
    val joystickX: Int? = null,
    val joystickY: Int? = null,
) {
    val drivesJoystick: Boolean get() = joystickX != null && joystickY != null
}

data class SliderConfig(
    val label: String,
    val min: Int,
    val max: Int,
    val initial: Int,
    /** Message template; {v} is replaced with the value. Empty = the slider sends nothing itself. */
    val format: String,
    /** "send" = normal slider; "speed" = scales the joystick output by value / max. */
    val role: String = "send",
) {
    val isSpeed: Boolean get() = role == "speed"
}

data class ControllerConfig(
    val title: String,
    val lineEnding: String,
    val sendIntervalMs: Long,
    val keepAliveMs: Long,
    val keepAliveMessage: String,
    val stopMessage: String,
    val stopButton: Boolean,
    val stopButtonLabel: String,
    /** true = STOP/START switch (joystick locked while stopped); false = momentary STOP only. */
    val stopLatch: Boolean,
    val startButtonLabel: String,
    /** Sent when START is pressed. Empty = just unlock the joystick. */
    val startMessage: String,
    val disconnectInBackground: Boolean,
    val joystick: JoystickConfig,
    val buttons: List<ButtonConfig>,
    val sliders: List<SliderConfig>,
    val valuePrefix: String,
    val hapticMessage: String,
    /** If the device sends this exact line, the app switches to running (STOP shown). Empty = unused. */
    val runningMessage: String,
    /** If the device sends this exact line, the app switches to stopped (START shown). Empty = unused. */
    val stoppedMessage: String,
) {
    companion object {
        const val MAX_BUTTONS = 8
        const val MAX_SLIDERS = 3
        private val ARROW_ICONS = setOf("", "left", "right", "up", "down")

        val DEFAULT_JSON: String = """
            {
              "title": "HC-05 Controller",
              "lineEnding": "\n",
              "sendIntervalMs": 50,
              "keepAliveMs": 100,
              "keepAliveMessage": "",
              "stopMessage": "X",
              "startMessage": "",
              "disconnectInBackground": true,
              "stopButton": { "enabled": true, "label": "STOP", "latch": true, "startLabel": "START" },
              "joystick": {
                "enabled": true,
                "format": "J,{x},{y}",
                "range": 100,
                "deadzone": 0.08,
                "invertX": false,
                "invertY": false
              },
              "buttons": [
                { "label": "A", "mode": "momentary", "press": "B,1,1", "release": "B,1,0" },
                { "label": "B", "mode": "momentary", "press": "B,2,1", "release": "B,2,0" },
                { "label": "C", "mode": "toggle",    "press": "B,3,1", "release": "B,3,0" },
                { "label": "D", "mode": "momentary", "press": "B,4,1", "release": "B,4,0" }
              ],
              "sliders": [
                { "label": "Slider", "min": 0, "max": 255, "initial": 0, "format": "S,{v}" }
              ],
              "feedback": {
                "valuePrefix": "V",
                "hapticMessage": "H",
                "runningMessage": "",
                "stoppedMessage": ""
              }
            }
        """.trimIndent()

        /** Parses a config. Missing keys fall back to defaults. Throws IllegalArgumentException with a readable message. */
        fun parse(text: String): ControllerConfig {
            try {
                val o = JSONObject(text)

                val j = o.optJSONObject("joystick") ?: JSONObject()
                val joystick = JoystickConfig(
                    enabled = j.optBoolean("enabled", true),
                    format = j.optString("format", "J,{x},{y}"),
                    range = j.optInt("range", 100).coerceIn(1, 32767),
                    deadzone = j.optDouble("deadzone", 0.08).toFloat().coerceIn(0f, 0.9f),
                    invertX = j.optBoolean("invertX", false),
                    invertY = j.optBoolean("invertY", false),
                )

                val buttons = objects(o.optJSONArray("buttons")).mapIndexed { i, b ->
                    val mode = b.optString("mode", "momentary")
                    require(mode == "momentary" || mode == "toggle") {
                        "Button ${i + 1}: mode must be \"momentary\" or \"toggle\""
                    }
                    val action = b.optString("action", "send")
                    require(action == "send" || action == "joystick") {
                        "Button ${i + 1}: action must be \"send\" or \"joystick\""
                    }
                    val icon = b.optString("icon", "")
                    require(icon in ARROW_ICONS) {
                        "Button ${i + 1}: icon must be \"left\", \"right\", \"up\", \"down\" or left out"
                    }
                    val joystick = action == "joystick"
                    ButtonConfig(
                        label = b.optString("label", "${i + 1}"),
                        toggle = mode == "toggle" && !joystick, // joystick buttons are always hold-to-move
                        press = if (joystick) "" else b.optString("press", "B,${i + 1},1"),
                        release = if (joystick) "" else b.optString("release", "B,${i + 1},0"),
                        icon = icon,
                        joystickX = if (joystick) b.optInt("x", 0).coerceIn(-100, 100) else null,
                        joystickY = if (joystick) b.optInt("y", 0).coerceIn(-100, 100) else null,
                    )
                }
                require(buttons.size <= MAX_BUTTONS) { "At most $MAX_BUTTONS buttons are supported" }

                val sliders = objects(o.optJSONArray("sliders")).mapIndexed { i, s ->
                    val min = s.optInt("min", 0)
                    val max = s.optInt("max", 255)
                    require(max > min) { "Slider ${i + 1}: max must be greater than min" }
                    val role = s.optString("role", "send")
                    require(role == "send" || role == "speed") {
                        "Slider ${i + 1}: role must be \"send\" or \"speed\""
                    }
                    if (role == "speed") require(min >= 0 && max > 0) { "Slider ${i + 1}: a speed slider can't go below 0" }
                    SliderConfig(
                        label = s.optString("label", "Slider ${i + 1}"),
                        min = min,
                        max = max,
                        initial = s.optInt("initial", min).coerceIn(min, max),
                        format = s.optString("format", if (role == "speed") "" else "S,{v}"),
                        role = role,
                    )
                }
                require(sliders.size <= MAX_SLIDERS) { "At most $MAX_SLIDERS sliders are supported" }

                val stop = o.optJSONObject("stopButton") ?: JSONObject()
                val fb = o.optJSONObject("feedback") ?: JSONObject()

                return ControllerConfig(
                    title = o.optString("title", "HC-05 Controller"),
                    lineEnding = o.optString("lineEnding", "\n"),
                    sendIntervalMs = o.optLong("sendIntervalMs", 50).coerceIn(10, 1000),
                    keepAliveMs = o.optLong("keepAliveMs", 100).coerceIn(0, 10_000),
                    keepAliveMessage = o.optString("keepAliveMessage", ""),
                    stopMessage = o.optString("stopMessage", "X"),
                    stopButton = stop.optBoolean("enabled", true),
                    stopButtonLabel = stop.optString("label", "STOP"),
                    stopLatch = stop.optBoolean("enabled", true) && stop.optBoolean("latch", true),
                    startButtonLabel = stop.optString("startLabel", "START"),
                    startMessage = o.optString("startMessage", ""),
                    disconnectInBackground = o.optBoolean("disconnectInBackground", true),
                    joystick = joystick,
                    buttons = buttons,
                    sliders = sliders,
                    valuePrefix = fb.optString("valuePrefix", "V"),
                    hapticMessage = fb.optString("hapticMessage", "H"),
                    runningMessage = fb.optString("runningMessage", ""),
                    stoppedMessage = fb.optString("stoppedMessage", ""),
                )
            } catch (e: JSONException) {
                throw IllegalArgumentException("Invalid JSON: ${e.message}")
            }
        }

        private fun objects(arr: JSONArray?): List<JSONObject> =
            if (arr == null) emptyList() else List(arr.length()) { arr.getJSONObject(it) }
    }
}
