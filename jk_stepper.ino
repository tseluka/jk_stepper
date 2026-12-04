// TB6600 + NEMA 23, hold-to-run over USB serial with an accel/decel ramp:
//   hold J = move left, hold K = move right, let go = stop.
// The PC script (z1_gamepad.py / jk_keys.py) sends 'j' or 'k' every 50 ms while held and 's' on release.
// If nothing arrives for HOLD_TIMEOUT_MS (key released, script closed, cable pulled), the motor ramps down.
//   x = emergency stop: stops instantly and frees the shaft (ENA off); the next j/k turns the driver back on.
//
// Starts at START_RPM (a speed the motor can jump to from rest), ramps up at ACCEL_RPM_PER_S to MAX_RPM,
// and ramps down at DECEL_RPM_PER_S on release (~0.17 s from 600 rpm). On the rack, 100 rpm is about 0.25 m/s,
// so 600 rpm is about 1.5 m/s. If it hums or stalls partway up, lower ACCEL_RPM_PER_S first, then MAX_RPM
// (more TB6600 current via SW4-SW6 also helps at high rpm).
// Wiring: D2 -> PUL+, D3 -> DIR+, D4 -> ENA+, and PUL-, DIR-, ENA- -> Uno GND.

const int  PIN_STEP = 2;                 // must stay D2 (fast pin writes below use port D bit 2)
const int  PIN_DIR  = 3;
const int  PIN_ENA  = 4;

const long  STEPS_PER_TURN   = 1600;     // TB6600 SW1-SW3 = OFF ON OFF
const bool  LEFT_DIR_LEVEL   = HIGH;     // DIR level that moves left; flip to LOW if J goes right
const float START_RPM        = 100;      // speed from rest (no ramp below this)
const float MAX_RPM          = 600;      // top speed
const float ACCEL_RPM_PER_S  = 1500;     // ramp up
const float DECEL_RPM_PER_S  = 3000;     // ramp down (release, direction change)
const unsigned long HOLD_TIMEOUT_MS = 200;   // ramp down if no j/k for this long
const unsigned long RAMP_US  = 1000;     // recompute speed this often (float math is too slow per step)

int  dir  = 0;                           // direction the motor is turning: +1 = left, -1 = right, 0 = stopped
int  want = 0;                           // commanded direction
bool timedOut = false;
float rpm = START_RPM;
unsigned long periodUs;
unsigned long lastStep, lastCmd, lastRamp;

unsigned long periodFor(float r) { return (unsigned long)(60000000.0 / (r * STEPS_PER_TURN)); }

void command(int d) {
  digitalWrite(PIN_ENA, LOW);            // driver on (in case x turned it off)
  lastCmd = millis();
  want = d;
  timedOut = false;
}

void startDir(int d) {
  bool level = d > 0 ? LEFT_DIR_LEVEL : !LEFT_DIR_LEVEL;
  digitalWrite(PIN_DIR, level);
  delayMicroseconds(10);                 // TB6600 needs DIR to settle before the next pulse
  dir = d;
  rpm = START_RPM;
  periodUs = periodFor(rpm);
  lastStep = micros();                   // starting from rest: no burst of catch-up steps
  Serial.print(d > 0 ? "J left" : "K right");
  Serial.println(level ? " (DIR HIGH)" : " (DIR LOW)");
}

void ramp(float dt) {
  if (dir == 0) {
    if (want != 0) startDir(want);
    return;
  }
  if (want == dir) {
    rpm += ACCEL_RPM_PER_S * dt;
    if (rpm > MAX_RPM) rpm = MAX_RPM;
  } else {                               // stopping or reversing: slow down first
    rpm -= DECEL_RPM_PER_S * dt;
    if (rpm <= START_RPM) {
      dir = 0;
      rpm = START_RPM;
      if (want == 0) Serial.println(timedOut ? "stop (timeout)" : "stop");
      return;                            // a reversal starts on the next ramp tick
    }
  }
  periodUs = periodFor(rpm);
}

void setup() {
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_ENA, OUTPUT);
  digitalWrite(PIN_ENA, LOW);            // LOW = motor enabled (holds position while stopped)
  periodUs = periodFor(rpm);
  Serial.begin(115200);
  Serial.println("ready: hold j / k to spin, release to stop, x = emergency stop");
  lastRamp = micros();
}

void loop() {
  while (Serial.available()) {
    switch (Serial.read()) {
      case 'j': case 'J': command(1);  break;
      case 'k': case 'K': command(-1); break;
      case 's': case 'S': case ' ': want = 0; break;
      case 'x': case 'X':
        dir = want = 0;
        rpm = START_RPM;
        digitalWrite(PIN_ENA, HIGH);     // HIGH = driver off, shaft turns freely
        Serial.println("E-STOP (driver off)");
        break;
      default: break;                    // ignore newlines and other keys
    }
  }

  if (want != 0 && millis() - lastCmd > HOLD_TIMEOUT_MS) { want = 0; timedOut = true; }

  unsigned long now = micros();
  if (now - lastRamp >= RAMP_US) {
    ramp((now - lastRamp) * 1e-6);
    lastRamp = now;
  }

  now = micros();
  if (dir != 0 && now - lastStep >= periodUs) {    // one step pulse
    if (now - lastStep > 4 * periodUs) lastStep = now;   // fell behind (e.g. Serial): don't burst
    else lastStep += periodUs;
    PORTD |= _BV(2);                     // D2 high
    delayMicroseconds(3);
    PORTD &= ~_BV(2);                    // D2 low
  }
}
