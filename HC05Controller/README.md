# HC-05 Controller

## Two editions, one codebase

This project builds two apps from the same code. They can be installed side by side.

| Edition | App name | Default config | Differences |
|---|---|---|---|
| `generic` | HC-05 Controller | `app/src/main/res/raw/default_config.json` | the original layout |
| `jusslakin` | JusSlakin' Joy | `app/src/jusslakin/res/raw/default_config.json` | arrow buttons drive the joystick, SPEED % slider, DIYables `JOYSTICK:x,y` format, green icon |

**Choosing which one to build:** open the **Build Variants** panel in Android Studio (View → Tool Windows →
Build Variants). Set *Active Build Variant* to `genericDebug` or `jusslakinDebug`, then run **Build → Build APK(s)**.
The APK ends up in `app/build/outputs/apk/<edition>/debug/` and is named `app-generic-debug.apk` or
`app-jusslakin-debug.apk`.

All features live in the shared code and are switched on by config. Only the name, icon color and built-in
config differ, so a fix or new feature goes into both editions automatically.


A configurable Android controller for devices that use an HC-05 (or HC-06) Classic Bluetooth serial module.
It works in both orientations:
- **Landscape:** messages on the left, joystick in the middle, STOP and buttons on the right.
- **Portrait:** center picture and messages side by side on top, joystick in the middle, STOP, buttons and sliders at the bottom. Blank white or transparent margins are trimmed off the left and right of the center picture.

Rotating the phone doesn't disconnect. If you rotate while touching the joystick, the joystick resets to center.
If the phone's auto-rotate is off, the app stays in whatever orientation the phone is locked to.

The screen has:

- **XY joystick** that snaps back to center
- **Up to 8 buttons**, each either momentary or toggle
- **Up to 3 sliders**
- **STOP button**
- **Feedback panel**: value tiles and a message log from the device, and the device can buzz the phone
- **Pictures**: an optional background and an optional center picture

Labels, the number of buttons and sliders, every message format, send rates and the stop behavior all come from a
**JSON config**. You can edit it in the app or import it from a file, so nothing about the device you're controlling
is built into the code.

Kotlin + Jetpack Compose, Android 8.0+ (minSdk 26).

---

## Safety / failsafe design

These defaults matter for anything that moves, so they're on out of the box.

| Mechanism | Where | Default |
|---|---|---|
| **Keep-alive**: the joystick is re-sent every `keepAliveMs` even when it isn't moving | app | 100 ms |
| **Link watchdog**: if nothing arrives for a while, all outputs stop | **firmware** | 400 ms in the demo sketch |
| **Stop message** is sent on the STOP button, on Disconnect, and whenever the app is paused (notification shade, dialog, app switch) | app | `X` |
| **Disconnect when the app leaves the screen** (home button, screen off, file picker) | app | on |
| Joystick returns to 0 on release *and* when a touch is interrupted | app | always |
| **✕ Close button** sends stop and disconnects before closing | app | always |
| **Connect / START / STOP button**: the joystick only drives while running. Every connect, disconnect, dropped link, interruption and config change goes back to stopped. | app | on |
| Radial **dead zone** around center | app | 8% |

**The firmware watchdog is the part that actually guarantees a stop.** The app can't send anything if the phone
crashes, the battery dies, the app is killed or the phone goes out of range. Keep the watchdog pattern from
`arduino/HC05_Controller_Demo` in your own firmware.

Test with the wheels or drive off the ground first, and keep the device's own controls and emergency stop working.
Don't rely on the phone as the only way to stop. You can also wire the HC-05 **STATE** pin to an input: it goes low
when the Bluetooth link drops, which gives the firmware a second, hardware-level signal.

---

## Config

Open **⚙ Settings → Controller config** to:
- **Edit** the JSON in the app
- **Import file** to load a `.json`
- **Export file** to save the current config
- **Reset to default**

If a config has an error, it's rejected with a message and the current config stays in place.

Config and picture changes take effect right away and are stored, so nothing is lost if the app is killed.
When you close with the **✕** button and something changed since the app was opened, you choose:
- **Save & close** keeps the changes.
- **Discard & close** restores the config and pictures you had when the app was opened.
Missing keys fall back to defaults. Examples are in `configs/`.

```json
{
  "title": "HC-05 Controller",
  "lineEnding": "\n",
  "sendIntervalMs": 50,
  "keepAliveMs": 100,
  "keepAliveMessage": "",
  "stopMessage": "X",
  "disconnectInBackground": true,
  "stopButton": { "enabled": true, "label": "STOP" },
  "joystick": {
    "enabled": true, "format": "J,{x},{y}", "range": 100,
    "deadzone": 0.08, "invertX": false, "invertY": false
  },
  "buttons": [
    { "label": "A", "mode": "momentary", "press": "B,1,1", "release": "B,1,0" },
    { "label": "C", "mode": "toggle",    "press": "B,3,1", "release": "B,3,0" }
  ],
  "sliders": [
    { "label": "Slider", "min": 0, "max": 255, "initial": 0, "format": "S,{v}" }
  ],
  "feedback": { "valuePrefix": "V", "hapticMessage": "H" }
}
```

| Key | Meaning |
|---|---|
| `title` | Shown in the top bar |
| `lineEnding` | Added after every message sent (`"\n"` or `"\r\n"`) |
| `sendIntervalMs` | How often joystick/slider changes are sent, at most (10–1000) |
| `keepAliveMs` | Re-send interval while connected. `0` disables it (not recommended for anything that moves). |
| `keepAliveMessage` | If empty, the joystick message is the keep-alive. If set, this message is sent instead. |
| `stopMessage` | Sent on STOP, on disconnect and when the app is paused. Empty = none. |
| `disconnectInBackground` | Disconnect when the app is no longer on screen |
| `stopButton.enabled` / `label` / `startLabel` | The big button above the controls. Blue **Connect** when disconnected, green **START** when stopped, red **STOP** when running. If `enabled` is false, it shows Disconnect when connected. |
| `stopButton.latch` | `true`: STOP/START switch, and the joystick is locked at center while stopped. `false`: STOP is a one-shot and the joystick is always live. |
| `startMessage` | Sent when START is pressed. Empty means START only unlocks the joystick. |
| `feedback.runningMessage` / `stoppedMessage` | Optional. When the device sends exactly this line, the button switches to STOP / START, so it can follow the device's real state. |
| `joystick.format` | `{x}` and `{y}` are replaced with integers in `-range..range`. Up and right are positive. |
| `joystick.deadzone` | Fraction of travel (0–0.9) treated as center. The rest is rescaled to full range. |
| `joystick.invertX` / `invertY` | Flip an axis |
| `buttons[]` | Up to 8. `momentary` sends `press` on touch and `release` on let-go. `toggle` alternates between `press` (on) and `release` (off) on each tap; its state is re-sent on reconnect. |
| `sliders[]` | Up to 3. `{v}` is replaced with the integer value. |
| `sliders[].role` | `"send"` (default) sends `format` as usual. `"speed"` scales the joystick output by value ÷ max, e.g. 30 of 100 sends 30% of full deflection. The joystick on screen still shows full travel, and arrow buttons are scaled too. A speed slider's `format` defaults to `""`, meaning it sends nothing itself. |
| `buttons[].action` | `"send"` (default) sends `press`/`release`. `"joystick"` moves the app's joystick to `x`,`y` (-100..100, up/right positive) while held. It's exactly like pushing the joystick there, so it obeys START/STOP and speed, and the knob moves on screen. |
| `buttons[].icon` | `"left"`, `"right"`, `"up"` or `"down"` shows an arrow instead of the label. |
| `feedback.valuePrefix` | Incoming `PREFIX,label,value` lines become value tiles (up to 9) |
| `feedback.hapticMessage` | When this exact incoming line arrives, the phone buzzes |

Any other incoming line is shown in the message log.

When the app connects, it immediately sends the current joystick position, the slider values and the toggle states.

---

## Getting the app onto your phone

**Android Studio:**
1. Open this folder in Android Studio.
2. Turn on USB debugging on the phone and plug it in.
3. Press ▶ Run.

**GitHub (no Android Studio):**
1. Push this folder to a GitHub repo.
2. The **Actions → Build APK** workflow runs on every push.
3. Download the `hc05-controller-apk` artifact and install the `.apk` on the phone.

## Using it

1. Pair the HC-05 in Android **Settings → Bluetooth**. The PIN is usually `1234` or `0000`.
2. Open the app, tap **Connect** and pick the HC-05.
3. To try it out, load the demo sketch onto an Uno or Nano.
   - The demo sketch matches the default config.
   - Put your own output code in `applyJoystick()` and `stopAll()`.

Wiring (Uno or Nano):
```
HC-05 VCC -> 5V          HC-05 GND -> GND
HC-05 TXD -> D10
HC-05 RXD <- D11 via divider: D11 --1kΩ--+--2kΩ-- GND
                                          |
                                     HC-05 RXD
```

## Troubleshooting

- **Can't connect**: Make sure no other device is connected to the module, and that the HC-05 is in data mode, not AT mode.
  The app tries the standard SPP connection first, then a channel-1 fallback.
- **The watchdog keeps tripping**:
  - SoftwareSerial on an Uno can drop bytes while it's transmitting.
  - You can lengthen `LINK_TIMEOUT_MS` a little or send fewer value tiles.
  - The best fix is a board with a spare hardware UART (Mega, ESP32, …).
- **Laggy**: At 9600 baud, the defaults use about 25% of the link. You can raise the baud rate with AT commands
  (`AT+UART=38400,0,0`) and also change `bt.begin(...)` to match.

## Code map

```
app/src/main/java/com/example/hc05controller/
  ControllerConfig.kt     config model, JSON parsing/validation, default config
  SppClient.kt            Bluetooth SPP connection, per-connection send queue, line reader
  ControllerViewModel.kt  send loop (rate limit + keep-alive), stop logic, config import/export, pictures
  MainActivity.kt         full screen, stop on pause / disconnect on stop
  ui/Controls.kt          Joystick, HoldButton, StopButton
  ui/ControllerScreen.kt  layout built from config, connect flow, settings + config editor
configs/                  default.json, example-drive.json
arduino/                  demo firmware with link watchdog
```
