/*
* DevCircle42
* First draft to run motors on the 4 wheels robot.
*
*/

const int nWheels = 4;
const int nCol = 3;
int PWMPin = 2;
int DFw = 0;
int DBw = 1;
int FL = 0;
int FR = 1;
int RL = 2;
int RR = 3;

//{ 2, 4, 3 } =>  PIN2 = IN1, PIN4 = IN2, PIN3 = PWM
int PinMapping[nWheels][nCol] = { { 2, 4, 3 }, { 6, 7, 5 }, { 8, 9, 10 }, { 12, 13, 11 } };

// -----------------------------
// Remote control layer (on top)
// -----------------------------
// Set to 1 to use remote-control inputs (2 DOF: throttle + steering).
// Set to 0 to keep running the original demo loop unchanged.
#define USE_REMOTE_CONTROL 1

// If no command arrives within this time, the robot stops.
static const unsigned long kControlTimeoutMs = 500;

// Input deadband for both axes (0..1). Helps avoid jitter around center.
static const float kDeadband = 0.05f;

// -----------------------------
// Helpers (no extra libraries)
// -----------------------------

static float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static float absf(float v) {
  return (v < 0.0f) ? -v : v;
}

static float applyDeadband(float v, float deadband) {
  if (v > -deadband && v < deadband) return 0.0f;
  // Rescale outside the deadband to keep full range and continuity.
  if (v > 0.0f) return (v - deadband) / (1.0f - deadband);
  return (v + deadband) / (1.0f - deadband);
}

static int floatToPwm(float v) {
  v = clampf(v, -1.0f, 1.0f);
  int pwm = (int)(v * 255.0f);
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;
  return pwm;
}

// -----------------------------
// Drive mixing (continuous + turn-in-place)
// -----------------------------
// throttle, steer in [-1..1]
// left  = throttle + steer
// right = throttle - steer
// Normalized continuously so outputs stay in [-1..1].
static void MixThrottleSteer(float throttle, float steer, float &outLeft, float &outRight) {
  throttle = clampf(throttle, -1.0f, 1.0f);
  steer = clampf(steer, -1.0f, 1.0f);

  float left = throttle + steer;
  float right = throttle - steer;

  float m = absf(left);
  float ar = absf(right);
  if (ar > m) m = ar;
  if (m > 1.0f) {
    left /= m;
    right /= m;
  }

  outLeft = left;
  outRight = right;
}

static void SetTankPwm(int leftPwm, int rightPwm) {
  // Left side: FL + RL, Right side: FR + RR
  SetSpeedAllWheels(leftPwm, rightPwm, leftPwm, rightPwm);
}

// -----------------------------
// Remote command parsing
// -----------------------------
// Serial protocol (simple, line-based):
//   Send two numbers per line: "<throttle> <steer>\n"
// Values can be either:
//   - [-1..1]  (normalized)
//   - [-100..100] (percent)
// Examples:
//   0.6 -0.2
//   60 -20

struct RemoteCommand {
  float throttle;
  float steer;
  unsigned long lastUpdateMs;
  bool valid;
};

static RemoteCommand g_cmd = { 0.0f, 0.0f, 0UL, false };

static bool parseOneFloat(const char *&p, float &out) {
  // Skip until potential number start
  while (*p && !((*p == '-') || (*p == '+') || (*p >= '0' && *p <= '9') || (*p == '.'))) p++;
  if (!*p) return false;

  bool neg = false;
  if (*p == '-' || *p == '+') {
    neg = (*p == '-');
    p++;
  }

  bool any = false;
  unsigned long intPart = 0;
  while (*p >= '0' && *p <= '9') {
    any = true;
    intPart = (intPart * 10UL) + (unsigned long)(*p - '0');
    p++;
  }

  float value = (float)intPart;
  if (*p == '.') {
    p++;
    float place = 0.1f;
    while (*p >= '0' && *p <= '9') {
      any = true;
      value += (float)(*p - '0') * place;
      place *= 0.1f;
      p++;
    }
  }

  if (!any) return false;
  out = neg ? -value : value;
  return true;
}

static bool parseTwoFloatsFromLine(const char *line, float &a, float &b) {
  const char *p = line;
  if (!parseOneFloat(p, a)) return false;
  if (!parseOneFloat(p, b)) return false;
  return true;
}

static void normalizeInputs(float &throttle, float &steer) {
  // Accept either normalized [-1..1] or percent [-100..100]
  if (absf(throttle) > 1.0f || absf(steer) > 1.0f) {
    throttle /= 100.0f;
    steer /= 100.0f;
  }
  throttle = clampf(throttle, -1.0f, 1.0f);
  steer = clampf(steer, -1.0f, 1.0f);
  throttle = applyDeadband(throttle, kDeadband);
  steer = applyDeadband(steer, kDeadband);
}

static bool readRemoteFromSerial(RemoteCommand &cmd) {
  static char buf[64];
  static unsigned int idx = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;

    if (c == '\n') {
      buf[idx] = '\0';
      idx = 0;

      float t = 0.0f, s = 0.0f;
      if (!parseTwoFloatsFromLine(buf, t, s)) {
        return false;
      }
      normalizeInputs(t, s);

      cmd.throttle = t;
      cmd.steer = s;
      cmd.lastUpdateMs = millis();
      cmd.valid = true;
      return true;
    }

    if (idx < (sizeof(buf) - 1)) {
      buf[idx++] = c;
    } else {
      // Overflow: drop the line
      idx = 0;
    }
  }

  return false;
}

static bool commandTimedOut(const RemoteCommand &cmd) {
  if (!cmd.valid) return true;
  return (millis() - cmd.lastUpdateMs) > kControlTimeoutMs;
}

void setup() {
  for (int i = 0; i < nWheels; i++) {
    for (int j = 0; j < nCol; j++) {
      pinMode(PinMapping[i][j], OUTPUT);
    }
  }

#if USE_REMOTE_CONTROL
  Serial.begin(115200);
  Serial.println("Remote control enabled.");
  Serial.println("Send per line: <throttle> <steer>  (in [-1..1] or [-100..100])");
  Serial.println("Examples: 0.5 -0.2   OR   50 -20");
#endif
}

// SetSpeed(0, 80)
// Speed = [-255, 255]
void SetSpeed(int MotorID, float speed) {
  int* WheelPins = PinMapping[MotorID];
  if (speed < 0) { //backwards
    digitalWrite(WheelPins[0], 0); 
    digitalWrite(WheelPins[1], 1);
    analogWrite(WheelPins[2], abs(speed));
  } else if (speed > 0) { 
    digitalWrite(WheelPins[0], 1);
    digitalWrite(WheelPins[1], 0);
    analogWrite(WheelPins[2], abs(speed));
  } else {
    digitalWrite(WheelPins[0], 0);
    digitalWrite(WheelPins[1], 0);
    analogWrite(WheelPins[2], 0);
  }
}

void SetSpeedAllWheels(float Sp_FL, float Sp_FR, float Sp_RL, float Sp_RR) {
  SetSpeed(FL, Sp_FL);
  SetSpeed(FR, Sp_FR);
  SetSpeed(RL, Sp_RL);
  SetSpeed(RR, Sp_RR);
}

void loop() {
#if USE_REMOTE_CONTROL
  // Update command (non-blocking)
  (void)readRemoteFromSerial(g_cmd);

  float throttle = 0.0f;
  float steer = 0.0f;
  if (!commandTimedOut(g_cmd)) {
    throttle = g_cmd.throttle;
    steer = g_cmd.steer;
  }

  float left = 0.0f;
  float right = 0.0f;
  MixThrottleSteer(throttle, steer, left, right);

  int leftPwm = floatToPwm(left);
  int rightPwm = floatToPwm(right);
  SetTankPwm(leftPwm, rightPwm);

  delay(10);
#else
  SetSpeedAllWheels(80,80,80,80);
  delay(2000);
  SetSpeedAllWheels(0, 0,0,0);
  delay(2000);
  SetSpeedAllWheels(-80,-80,-80,-80);
  delay(2000);
  SetSpeedAllWheels(0, 0,0,0);
  delay(2000);
#endif
}
