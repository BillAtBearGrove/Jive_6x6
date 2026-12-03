/*
  HC-05 Controller demo sketch (Arduino Uno / Nano), matching the app's DEFAULT config.

  Wiring
    HC-05 VCC -> 5V        HC-05 GND -> GND
    HC-05 TXD -> D10       (Arduino receives)
    HC-05 RXD <- D11 through a voltage divider (1k from D11, 2k to GND); the HC-05 RX pin is 3.3V
  HC-05 default data-mode baud rate is 9600.

  SAFETY / FAILSAFE
    The app re-sends the joystick every keepAliveMs (default 100 ms) while connected.
    If nothing arrives for LINK_TIMEOUT_MS, this sketch calls stopAll().
    It also calls stopAll() when it receives the stop message ("X" by default)
    and when the app disconnects cleanly (the app sends "X" first).
    This watchdog is what actually guarantees a stop if the phone dies, crashes,
    goes out of range or the app is killed. Keep it in whatever firmware you write.

  Demo behaviour (replace with your own outputs)
    Joystick  -> applyJoystick(x, y) placeholder, prints to USB Serial
    Button 1  -> built-in LED (pin 13) on while held
    Button 3  -> (toggle in default config) nothing yet, just reported
    Button 4  -> sends "H" back, which buzzes the phone
    Slider    -> PWM on pin 9 (0..255)
    Every 500 ms it sends value tiles: Link, Joystick, Slider, A0
*/
#include <SoftwareSerial.h>

SoftwareSerial bt(10, 11); // RX, TX

const int LED_PIN = 13;
const int PWM_PIN = 9;

// Must be comfortably longer than the app's keepAliveMs (100 ms default) to ride out a few
// dropped messages, but short enough to stop quickly.
const unsigned long LINK_TIMEOUT_MS = 400;

char line[48];
byte len = 0;

int joyX = 0, joyY = 0, slider = 0;
bool linkOk = false;
unsigned long lastRxMs = 0;
unsigned long lastTelemetry = 0;

// ---------------------------------------------------------------------------------
// Put your real output code in these two functions.

void applyJoystick(int x, int y) {
  // x, y are -100..100 with the default config ("range": 100). Drive your outputs here.
}

void stopAll() {
  joyX = 0;
  joyY = 0;
  applyJoystick(0, 0);
  // Also force any motor driver / outputs to a safe state here.
}
// ---------------------------------------------------------------------------------

void handle(char *s) {
  int a, b;
  switch (s[0]) {
    case 'J':
      if (sscanf(s, "J,%d,%d", &a, &b) == 2) {
        joyX = constrain(a, -100, 100);
        joyY = constrain(b, -100, 100);
        applyJoystick(joyX, joyY);
      }
      break;
    case 'X':
      stopAll();
      Serial.println(F("STOP received"));
      break;
    case 'S':
      if (sscanf(s, "S,%d", &a) == 1) {
        slider = constrain(a, 0, 255);
        analogWrite(PWM_PIN, slider);
      }
      break;
    case 'B':
      if (sscanf(s, "B,%d,%d", &a, &b) == 2) {
        if (a == 1) digitalWrite(LED_PIN, b ? HIGH : LOW);
        if (a == 4 && b == 1) bt.println("H");
        bt.print(F("Button "));
        bt.print(a);
        bt.println(b ? F(" on") : F(" off"));
      }
      break;
  }
}

void setup() {
  Serial.begin(115200);
  bt.begin(9600);
  pinMode(LED_PIN, OUTPUT);
  pinMode(PWM_PIN, OUTPUT);
  stopAll();
  Serial.println(F("HC-05 controller demo ready"));
}

void loop() {
  while (bt.available()) {
    char c = bt.read();
    if (c == '\n') {
      line[len] = 0;
      if (len > 0) {
        handle(line);
        lastRxMs = millis();
        if (!linkOk) {
          linkOk = true;
          Serial.println(F("Link up"));
        }
      }
      len = 0;
    } else if (c != '\r' && len < sizeof(line) - 1) {
      line[len++] = c;
    }
  }

  // Failsafe watchdog
  if (linkOk && millis() - lastRxMs > LINK_TIMEOUT_MS) {
    linkOk = false;
    stopAll();
    Serial.println(F("Link timeout -> stopped"));
  }

  if (millis() - lastTelemetry >= 500) {
    lastTelemetry = millis();
    if (linkOk) {
      bt.println(F("V,Link,OK"));
      bt.print(F("V,Joystick,")); bt.print(joyX); bt.print('/'); bt.println(joyY);
      bt.print(F("V,Slider,")); bt.println(slider);
      bt.print(F("V,A0,")); bt.println(analogRead(A0));
    }
  }
}
