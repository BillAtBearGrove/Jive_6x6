// Arduino Mega 2560 + HC-05 on Serial3 (TX3 = pin 14, RX3 = pin 15)
//
// Wiring (crossover, plus shared ground):
//   Mega TX3 (14) -> 1k -> HC-05 RXD, with 2k from RXD to GND (5 V -> 3.3 V divider)
//   Mega RX3 (15) <- HC-05 TXD (no divider needed)
//   HC-05 GND     -- Mega GND
//   HC-05 VCC     <- your buck converter (5 V for most 6-pin carrier boards)
//
// IMPORTANT: the wire format of the DIYables app is not documented anywhere
// I could reach, so this sketch does two things:
//   1. DEBUG_RAW = true prints every byte the app sends (hex) to the USB
//      Serial Monitor, so you can see the real format.
//   2. A tolerant parser accepts any line that contains exactly two numbers
//      (e.g. "10,-20", "X:10 Y:-20", "10 -20") as joystick X and Y.
// Once you know the real format, replace parseJoystick() with an exact one.

#define BT Serial3

const unsigned long BT_BAUD        = 9600;   // HC-05 data-mode default
const bool          DEBUG_RAW      = true;   // turn off once everything works
const bool          DEBUG_XY       = true;   // just shows xy
const uint8_t       LINE_MAX       = 48;
const unsigned long LINE_IDLE_MS   = 30;     // treat a pause as end of message
const unsigned long JOY_TIMEOUT_MS = 500;    // no message for this long -> stop

// Latest joystick values, -100..100. Other code reads these.
int  joyX = 0;
int  joyY = 0;
bool joyFresh = false;                // false when the link has gone quiet
unsigned long lastJoyMs = 0;

static char    buf[LINE_MAX];
static uint8_t bufLen = 0;
static unsigned long lastByteMs = 0;

static int clamp100(long v) {
  if (v > 100) return 100;
  if (v < -100) return -100;
  return (int)v;
}

// Accepts a line with exactly two numbers; anything else is rejected.
bool parseJoystick(const char* s, int& x, int& y) {
  long v[3];
  uint8_t count = 0;
  while (*s) {
    bool neg = (*s == '-') && (s[1] >= '0' && s[1] <= '9');
    if (neg || (*s >= '0' && *s <= '9')) {
      if (neg) s++;
      long val = 0;
      while (*s >= '0' && *s <= '9') {
        if (val < 100000L) val = val * 10 + (*s - '0');
        s++;
      }
      if (*s == '.') {                       // skip a fractional part
        s++;
        while (*s >= '0' && *s <= '9') s++;
      }
      if (count < 3) v[count] = neg ? -val : val;
      count++;
    } else {
      s++;
    }
  }
  if (count != 2) return false;
  x = clamp100(v[0]);
  y = clamp100(v[1]);
  return true;
}

static void processLine() {
  buf[bufLen] = '\0';
  int x, y;
  if (bufLen > 0 && parseJoystick(buf, x, y)) {
    joyX = x;
    joyY = y;
    joyFresh = true;
    lastJoyMs = millis();
    if (DEBUG_RAW || DEBUG_XY) {
      Serial.print("joystick X=");
      Serial.print(joyX);
      Serial.print(" Y=");
      Serial.println(joyY);
    }
  } else if (DEBUG_RAW && bufLen > 0) {
    Serial.print("unrecognized: ");
    Serial.println(buf);
  }
  bufLen = 0;
}

void setup() {
  Serial.begin(115200);   // USB debug
  BT.begin(BT_BAUD);      // HC-05
  Serial.println("HC-05 joystick listener ready");
}

void loop() {
  // Read everything that has arrived, without blocking.
  while (BT.available() > 0) {
    int c = BT.read();
    lastByteMs = millis();

    if (DEBUG_RAW) {                      // shows terminators too (0A / 0D)
      if (c < 16) Serial.print('0');
      Serial.print(c, HEX);
      Serial.print(' ');
    }

    if (c == '\n' || c == '\r') {
      processLine();
    } else if (bufLen < LINE_MAX - 1) {
      buf[bufLen++] = (char)c;
    } else {
      bufLen = 0;                         // overlong garbage: drop it
    }
  }

  // If the app sends messages with no terminator, a short pause ends one.
  if (bufLen > 0 && (millis() - lastByteMs) > LINE_IDLE_MS) {
    processLine();
  }

  // Failsafe: if messages stop (app closed, out of range), centre the stick.
  if (joyFresh && (millis() - lastJoyMs) > JOY_TIMEOUT_MS) {
    joyFresh = false;
    joyX = 0;
    joyY = 0;
    if (DEBUG_RAW) Serial.println("\njoystick timeout -> 0,0");
  }
}