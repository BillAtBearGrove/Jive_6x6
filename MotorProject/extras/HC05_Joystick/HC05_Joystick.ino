// Arduino Mega 2560 + HC-05 on Serial3 (TX3 = pin 14, RX3 = pin 15)
//
// Wiring (crossover, plus shared ground):
//   Mega TX3 (14) -> 1k -> HC-05 RXD, with 2k from RXD to GND (5 V -> 3.3 V divider)
//   Mega RX3 (15) <- HC-05 TXD (no divider needed)
//   HC-05 GND     -- Mega GND
//   HC-05 VCC     <- your buck converter (5 V for most 6-pin carrier boards)
//
// The DIYables app joystick sends one text line per update:
//     JOYSTICK:<x>,<y>\n        e.g.  JOYSTICK:11,70   or   JOYSTICK:-24,-97
// with x and y from -100 to 100. This format was read from a real hex dump of
// the app, not from documentation. parseJoystick() accepts exactly that and
// rejects everything else.
//
// DEBUG_RAW = true prints every received byte (hex) and each parsed result to
// the USB Serial Monitor. Turn it off once everything works.

#define BT Serial3

const unsigned long BT_BAUD        = 9600;   // HC-05 data-mode default
const bool          DEBUG_RAW      = true;   // turn off once everything works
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

// Exact parser for "JOYSTICK:<x>,<y>" (line terminator already stripped).
// Returns false, leaving x and y untouched, for anything that doesn't match.
bool parseJoystick(const char* s, int& x, int& y) {
  static const char PREFIX[] = "JOYSTICK:";
  const size_t plen = sizeof(PREFIX) - 1;
  if (strncmp(s, PREFIX, plen) != 0) return false;

  char* p;
  const char* start = s + plen;
  long a = strtol(start, &p, 10);                 // X
  if (p == start || *p != ',') return false;

  const char* second = p + 1;
  long b = strtol(second, &p, 10);                // Y
  if (p == second || *p != '\0') return false;    // no digits, or junk after Y

  x = clamp100(a);
  y = clamp100(b);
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
    if (DEBUG_RAW) {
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
