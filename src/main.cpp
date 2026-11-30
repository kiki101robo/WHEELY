#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO055.h>
#include <ESP32Servo.h>
#include <Bluepad32.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <stdint.h>
#include <math.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;

// pins
static const u16 SLPIN = 18;
static const u16 SRPIN = 19;
static const u16 SDAPIN = 21;
static const u16 SCLPIN = 22;

static const u16 AIN1PIN = 25;
static const u16 AIN2PIN = 26;
static const u16 PWMAPIN = 27;

static const u16 BIN1PIN = 13;
static const u16 BIN2PIN = 15;
static const u16 PWMBPIN = 5;

static const u16 STBYPIN = 14;

// servo angles
// measured on WHEELY (left and right mirror each other: right = 180 - left)
static const int slCrouch = 90;
static int slStand  = 65;   // taller (was 70; stock 150)
static const int srCrouch = 90;
static int srStand  = 115;  // taller (was 110; stock 50)

// motor pwm setup
static const u8 pwmaCh = 6;
static const u8 pwmbCh = 7;
static const u32 pwmFreq = 20000;
static const u8 pwmRes = 8;

// imu setup
static const u8 bnoAdr = 0x28;
static const u16 bnoModel = 55;

// objects
Servo sl;
Servo sr;
Adafruit_BNO055 bno(bnoModel, bnoAdr);
GamepadPtr gamepad;

// controller buttons and sticks
struct ControllerState {
  bool a, b, x, y;
  float leftX;
  float leftY;
};

ControllerState xboxCtrl;

// last button states
bool lastA = false;
bool lastB = false;
bool lastX = false;
bool lastY = false;

bool leftLegState = false;
bool rightLegState = false;

bool posState = true; // true = standing, false = crouching

static const float motorSign = -1.0f;

// left stick setup
static const int stickDeadband = 60;
static const int stickRawMax = 512;

// balance mode tuning
struct BalanceTune {
  const char* name;

  float targetPitch;

  float kp;
  float ki;
  float kd;

  float driftBrakeSign;
  float driftBrakeK;
  float driftBrakeMax;
  float driftBrakeDecay;

  float driveLeanSign;
  float maxDriveLeanDeg;
  float driveResponse;

  float turnSign;
  float maxTurnOut;
  float turnResponse;

  float fallAngle;
};

// standing values
static BalanceTune standingTune = {
  "standing",

  // targetPitch:
  // 1.05 = tuned on WHEELY (original 2Will value was 4.45)
  1.05f,

  // kp:
  38.0f,

  // ki:
  0.0f,   // set to 0 (was 1.0 while tuning on WHEELY)

  // kd:
  0.42f,

  // driftBrakeSign:
  1.0f,

  // driftBrakeK:
  0.035f,

  // driftBrakeMax:
  1.0f,

  // driftBrakeDecay:
  1.2f,

  // driveLeanSign:
  -1.0f,

  // maxDriveLeanDeg:
  5.4f,

  // driveResponse:
  26.0f,

  // turnSign:
  1.0f,

  // maxTurnOut:
  75.0f,

  // turnResponse:
  325.0f,

  // fallAngle:
  // safety cutoff
  38.0f
};

// crouching values
static BalanceTune crouchingTune = {
  "crouching",

  // targetPitch:
  2.35f,

  // kp:
  34.0f,

  // ki:
  0.0f,

  // kd:
  0.40f,

  // driftBrakeSign:
  1.0f,

  // driftBrakeK:
  0.035f,

  // driftBrakeMax:
  1.0f,

  // driftBrakeDecay:
  1.0f,

  // driveLeanSign:
  -1.0f,

  // maxDriveLeanDeg:
  4.0f,

  // driveResponse:
  26.0f,

  // turnSign:
  1.0f,

  // maxTurnOut:
  75.0f,

  // turnResponse:
  325.0f,

  // fallAngle:
  // safety cutoff
  35.0f
};

// active pid values
static float balanceKp = 0.0f;
static float balanceKi = 0.0f;
static float balanceKd = 0.0f;

// motor output limits
static const float outDeadband = 5.0f;
static const int minBalancePwm = 15;
static const int maxBalancePwm = 255;

// pid memory
static float balanceIntegral = 0.0f;
static float balancePrevErr = 0.0f;

// movement memory
static float driftBrakeBias = 0.0f;
static float driveLeanBias = 0.0f;
static float turnOutFiltered = 0.0f;
static float lastMotorOut = 0.0f;

// imu memory
static float pitchFiltered = 0.0f;
static float targetPitchDeg = 5.25f;

// timing
static u32 lastUs = 0;
static u32 lastPrintMs = 0;

// mode memory
static bool lastCrouchingMode = false;

// helper functions
static inline float clampf(float x, float lo, float hi) {
  return (x < lo) ? lo : (x > hi) ? hi : x;
}

static inline int clampi(int x, int lo, int hi) {
  return (x < lo) ? lo : (x > hi) ? hi : x;
}

static inline float moveTowardZero(float x, float amount) {
  if (x > amount) {
    return x - amount;
  }

  if (x < -amount) {
    return x + amount;
  }

  return 0.0f;
}

static inline float moveToward(float current, float target, float amount) {
  if (current < target) {
    current += amount;
    if (current > target) {
      current = target;
    }
  } else if (current > target) {
    current -= amount;
    if (current < target) {
      current = target;
    }
  }

  return current;
}

static float axisToUnit(int raw) {
  int mag = abs(raw);

  if (mag < stickDeadband) {
    return 0.0f;
  }

  float unit = (float)(mag - stickDeadband) / (float)(stickRawMax - stickDeadband);
  unit = clampf(unit, 0.0f, 1.0f);

  return raw > 0 ? unit : -unit;
}

static int makeMotorPwm(float motorOut) {
  if (fabsf(motorOut) < outDeadband) {
    return 0;
  }

  int pwm = (int)fabsf(motorOut);

  if (pwm > 0 && pwm < minBalancePwm) {
    pwm = minBalancePwm;
  }

  return clampi(pwm, 0, maxBalancePwm);
}

static void resetPid() {
  balanceIntegral = 0.0f;
  balancePrevErr = 0.0f;
  driftBrakeBias = 0.0f;
  driveLeanBias = 0.0f;
  turnOutFiltered = 0.0f;
  lastMotorOut = 0.0f;
}

// motor controls
void motorStop(int m) {
  if (m == 0) {
    digitalWrite(AIN1PIN, LOW);
    digitalWrite(AIN2PIN, LOW);
    ledcWrite(pwmaCh, 0);
  } else {
    digitalWrite(BIN1PIN, LOW);
    digitalWrite(BIN2PIN, LOW);
    ledcWrite(pwmbCh, 0);
  }
}

void motorForward(int m, u8 speed) {
  if (m == 0) {
    digitalWrite(AIN1PIN, HIGH);
    digitalWrite(AIN2PIN, LOW);
    ledcWrite(pwmaCh, speed);
  } else {
    digitalWrite(BIN1PIN, LOW);
    digitalWrite(BIN2PIN, HIGH);
    ledcWrite(pwmbCh, speed);
  }
}

void motorReverse(int m, u8 speed) {
  if (m == 0) {
    digitalWrite(AIN1PIN, LOW);
    digitalWrite(AIN2PIN, HIGH);
    ledcWrite(pwmaCh, speed);
  } else {
    digitalWrite(BIN1PIN, HIGH);
    digitalWrite(BIN2PIN, LOW);
    ledcWrite(pwmbCh, speed);
  }
}

void stopBothMotors() {
  motorStop(0);
  motorStop(1);
}

static void driveMotorSigned(int motor, float output) {
  output = clampf(output, -maxBalancePwm, maxBalancePwm);

  int pwm = makeMotorPwm(output);

  if (pwm == 0) {
    motorStop(motor);
  } else if (output > 0) {
    motorForward(motor, pwm);
  } else {
    motorReverse(motor, pwm);
  }
}

// controller connection
void onConnected(GamepadPtr gp) {
  gamepad = gp;
}

void onDisconnected(GamepadPtr gp) {
  gamepad = nullptr;
}

bool readController(ControllerState& s) {
  if (!gamepad || !gamepad->isConnected()) {
    return false;
  }

  const uint8_t btn = gamepad->buttons();

  s.a = btn & BUTTON_A;
  s.b = btn & BUTTON_B;
  s.x = btn & BUTTON_X;
  s.y = btn & BUTTON_Y;

  s.leftX = axisToUnit(gamepad->axisX());
  s.leftY = axisToUnit(gamepad->axisY());

  return true;
}

// =====================================================================
// MODES (chosen from a menu at start-up, Serial Monitor 115200):
//   1 = CHECK   - test the IMU, motors and servos one at a time
//   2 = BALANCE - calibrate stand + crouch, then balance in place
//   3 = DRIVE   - calibrate stand + crouch, then balance and drive (keyboard / controller)
// =====================================================================
static const u8 BOOTPIN = 0;             // BOOT button on the ESP32 dev board
static const u8 testPwm = 120;           // motor speed used in the checks (~47%)

static bool checkMode = false;
static bool imuDetected = false;

static void flushSerialInput() {
  while (Serial.available()) Serial.read();
}

static void countdown(const char* what) {
  Serial.print(what);
  Serial.print(" in ");
  for (int i = 3; i > 0; i--) { Serial.print(i); Serial.print("... "); delay(1000); }
  Serial.println();
}

// ---------- i: IMU, live for 10 s ----------
static void checkImu() {
  Serial.println();
  Serial.println("=== IMU TEST (10 s) ===");
  if (!imuDetected) {
    imuDetected = bno.begin();
    if (imuDetected) { delay(100); bno.setExtCrystalUse(true); }
  }
  if (!imuDetected) {
    Serial.println("FAIL: BNO055 not found (SDA=21, SCL=22, addr 0x28). Check it is seated the right way round.");
    return;
  }
  Serial.println("BNO055 found. Tilt the robot forward/back and side to side...");
  float minP = 999, maxP = -999;
  u32 t0 = millis();
  while (millis() - t0 < 10000) {
    imu::Vector<3> e = bno.getVector(Adafruit_BNO055::VECTOR_EULER);
    if (!isnan(e.y())) { minP = min(minP, (float)e.y()); maxP = max(maxP, (float)e.y()); }
    Serial.print("  pitch="); Serial.print(e.y(), 1);
    Serial.print("  roll=");  Serial.print(e.z(), 1);
    Serial.print("  yaw=");   Serial.println(e.x(), 1);
    delay(200);
  }
  Serial.print("Pitch range: "); Serial.print(minP, 1); Serial.print(" .. "); Serial.println(maxP, 1);
  Serial.println(maxP - minP > 10.0f ? "PASS: IMU responds to tilt." : "Pitch barely changed - tilt more, or the IMU is not responding.");
}

// ---------- m: motors ----------
static void runMotor(int m, bool forward, const char* label) {
  Serial.println(label);
  if (forward) motorForward(m, testPwm); else motorReverse(m, testPwm);
  delay(2000);
  motorStop(m);
  delay(300);
}

static void checkMotors() {
  Serial.println();
  Serial.println("=== MOTOR TEST === (12 V on J1, wheels OFF the ground)");
  countdown("Starting");
  runMotor(0, true,  "LEFT motor (J3)  FORWARD 2 s");
  runMotor(0, false, "LEFT motor (J3)  REVERSE 2 s");
  runMotor(1, true,  "RIGHT motor (J2) FORWARD 2 s");
  runMotor(1, false, "RIGHT motor (J2) REVERSE 2 s");
  stopBothMotors();
  Serial.println("Done. FORWARD should turn each wheel toward the robot's front.");
  Serial.println("A wheel going the wrong way -> swap that motor's red/black wires.");
}

// ---------- s: servos ----------
static void moveServo(Servo& s, int stand, int crouch, const char* label) {
  Serial.print(label); Serial.println(": stand -> crouch -> stand");
  s.write(stand);  delay(800);
  s.write(crouch); delay(1200);
  s.write(stand);  delay(1200);
}

static void checkServos() {
  Serial.println();
  Serial.println("=== SERVO TEST === (6 V on J5, legs free to move)");
  countdown("Starting");
  moveServo(sl, slStand, slCrouch, "LEFT servo (pin 18)");
  moveServo(sr, srStand, srCrouch, "RIGHT servo (pin 19)");
  Serial.println("Done. Each leg should have moved down to crouch and back up.");
}

static void checkLeftServo() {
  Serial.println();
  Serial.println("=== LEFT SERVO TEST === (J7, pin 18, 6 V on J5)");
  countdown("Starting");
  moveServo(sl, slStand, slCrouch, "LEFT servo (pin 18)");
  Serial.println("Done. The LEFT leg should have moved down to crouch and back up.");
}

static void checkRightServo() {
  Serial.println();
  Serial.println("=== RIGHT SERVO TEST === (J6, pin 19, 6 V on J5)");
  countdown("Starting");
  moveServo(sr, srStand, srCrouch, "RIGHT servo (pin 19)");
  Serial.println("Done. The RIGHT leg should have moved down to crouch and back up.");
}

// ---------- motor toggles: each motor runs until toggled off ----------
static int leftDir = 0;    // 1 = forward, -1 = reverse, 0 = off
static int rightDir = 0;

static void applyMotor(int m, int dir) {
  if (dir > 0) motorForward(m, testPwm);
  else if (dir < 0) motorReverse(m, testPwm);
  else motorStop(m);
}

static const char* dirText(int d) { return d > 0 ? "FORWARD" : d < 0 ? "REVERSE" : "off"; }

static void toggleMotor(int m, int dir) {
  int& cur = (m == 0) ? leftDir : rightDir;
  cur = (cur == dir) ? 0 : dir;      // same key again turns it off
  applyMotor(m, cur);
  Serial.print("LEFT motor (J3): "); Serial.print(dirText(leftDir));
  Serial.print("   |   RIGHT motor (J2): "); Serial.println(dirText(rightDir));
}

static void wasdMotors(char k) {
  int l = 0, r = 0;
  if (k == 'w') { l =  1; r =  1; }            // both forward
  if (k == 's') { l = -1; r = -1; }            // both backward
  if (k == 'a') { l = -1; r =  1; }            // spin left
  if (k == 'd') { l =  1; r = -1; }            // spin right
  if ((l || r) && leftDir == l && rightDir == r) { l = 0; r = 0; }   // same key again = stop
  leftDir = l; rightDir = r;
  applyMotor(0, l); applyMotor(1, r);
  Serial.print("LEFT motor (J3): "); Serial.print(dirText(leftDir));
  Serial.print("   |   RIGHT motor (J2): "); Serial.println(dirText(rightDir));
}

static void stopToggles() {
  leftDir = 0; rightDir = 0;
  stopBothMotors();
}

// ---------- a: manual servo angle mode ----------
// type e.g.  l120  (left to 120 deg) or  r60  (right to 60 deg), then Enter.  q = quit.
static int slAngleNow = slStand;
static int srAngleNow = srStand;

static void servoAngleMode() {
  Serial.println();
  Serial.println("=== MANUAL SERVO ANGLE MODE ===");
  Serial.println("Type  l<angle>  for the LEFT servo (J7) or  r<angle>  for the RIGHT servo (J6), then Enter.");
  Serial.println("Examples:  l150   r50   l90     Angle range 0-180.   q + Enter = back to menu.");
  Serial.print("Now: LEFT = "); Serial.print(slAngleNow); Serial.print("   RIGHT = "); Serial.println(srAngleNow);
  flushSerialInput();
  String line = "";
  while (true) {
    if (!Serial.available()) { delay(5); continue; }
    char c = Serial.read();
    if (c == 27) { Serial.println(); Serial.println("Leaving angle mode."); return; }
    if (c == '\r' || c == '\n') {
      if (line.length() == 0) continue;
      Serial.println();
      line.trim();
      line.toLowerCase();
      if (line == "q") { Serial.println("Leaving angle mode."); return; }
      char which = line.charAt(0);
      String num = line.substring(1);
      num.trim();
      bool ok = (which == 'l' || which == 'r') && num.length() > 0;
      for (unsigned i = 0; ok && i < num.length(); i++) if (!isdigit(num.charAt(i))) ok = false;
      if (!ok) {
        Serial.println("Not understood. Use e.g.  l120  or  r60  (or q to quit).");
      } else {
        int a = clampi((int)num.toInt(), 0, 180);
        if (which == 'l') { slAngleNow = a; sl.write(a); }
        else              { srAngleNow = a; sr.write(a); }
        Serial.print("LEFT = "); Serial.print(slAngleNow); Serial.print("   RIGHT = "); Serial.println(srAngleNow);
      }
      line = "";
    } else if (c == 8 || c == 127) {          // backspace
      if (line.length()) { line.remove(line.length() - 1); Serial.print("\b \b"); }
    } else {
      line += c;
      Serial.print(c);                        // echo so you can see what you type
    }
  }
}

// ---------- b: live balance test (hold the robot in the air) ----------
// Motors react to forward/back tilt (pitch) using the real balance gain.
// Legs react to side tilt (roll): the low side extends, the high side folds.
static const float rollLegSign = 1.0f;   // flip to -1.0f if the legs react the wrong way
static const float rollFullDeg = 20.0f;  // roll (deg) that gives full leg travel

static int legAngle(float h, int stand, int crouch) {   // h: 0 = crouch, 1 = stand
  h = clampf(h, 0.0f, 1.0f);
  return (int)lroundf(crouch + h * (stand - crouch));
}

static void printTuneLine(const BalanceTune& t);   // defined further down

// tuning keys shared by the live test: returns true if the key changed a value
static bool liveTuneKey(char k, BalanceTune& t) {
  switch (k) {
    case 'u': t.kp += 1.0f; break;
    case 'j': t.kp = max(0.0f, t.kp - 1.0f); break;
    case 'i': t.ki += 0.1f; break;
    case 'k': t.ki = max(0.0f, t.ki - 0.1f); break;
    case 'o': t.kd += 0.02f; break;
    case 'l': t.kd = max(0.0f, t.kd - 0.02f); break;
    case '+': case '=': t.targetPitch += 0.1f; break;
    case '-': case '_': t.targetPitch -= 0.1f; break;
    case 'v': break;
    default: return false;
  }
  return true;
}

static const int slExtend = 50;    // most-extended leg angles (mechanical limit side)
static const int srExtend = 130;

static void liveBalanceTest() {
  Serial.println();
  Serial.println("=== LIVE BALANCE TEST === (12 V on J1, 6 V on J5, hold the robot IN THE AIR)");
  if (!imuDetected) { Serial.println("IMU not detected - run i first."); return; }
  Serial.println("Full PID on the wheels (same as BALANCE mode).  Side tilt -> legs level it.");
  Serial.println("Tune live: u/j kp  i/k ki  o/l kd  +/- target  v show.   Any other key = stop.");
  countdown("Starting");
  flushSerialInput();

  BalanceTune& t = standingTune;
  float integral = 0.0f, prevErr = 0.0f;
  u32 lastUs = micros(), lastPrint = 0;
  bool stop = false;

  while (!stop) {
    // keys: tune, or stop
    while (Serial.available()) {
      char k = tolower(Serial.read());
      if (k == '\r' || k == '\n') continue;
      if (liveTuneKey(k, t)) { integral = 0.0f; Serial.println(); printTuneLine(t); Serial.println(); }
      else { stop = true; }
    }

    u32 now = micros();
    float dt = clampf((now - lastUs) / 1000000.0f, 0.001f, 0.03f);
    lastUs = now;

    imu::Vector<3> e = bno.getVector(Adafruit_BNO055::VECTOR_EULER);
    float pitch = e.y();
    float roll  = e.z();

    // wheels: full PID
    float err = pitch - t.targetPitch;
    integral = clampf(integral + err * dt, -20.0f, 20.0f);
    float deriv = clampf((err - prevErr) / dt, -250.0f, 250.0f);
    prevErr = err;
    float out = motorSign * (t.kp * err + t.ki * integral + t.kd * deriv);
    out = clampf(out, -150.0f, 150.0f);          // gentle limit for the test
    driveMotorSigned(0, out);
    driveMotorSigned(1, out);

    // legs: level the body side to side, around the stand pose
    float d = rollLegSign * clampf(roll / rollFullDeg, -1.0f, 1.0f) * 20.0f;
    int la = (int)clampf(slStand - d, slExtend, slCrouch);
    int ra = (int)clampf(srStand - d, srCrouch, srExtend);
    sl.write(la);
    sr.write(ra);

    if (millis() - lastPrint > 150) {
      lastPrint = millis();
      char line[110];
      snprintf(line, sizeof(line), "\rpitch %6.1f | roll %6.1f | out %5.0f | L %3d R %3d | kp %.1f ki %.2f kd %.2f tgt %.2f  ",
               pitch, roll, out, la, ra, t.kp, t.ki, t.kd, t.targetPitch);
      Serial.print(line);
    }
    delay(5);
  }
  flushSerialInput();
  stopBothMotors();
  sl.write(slStand);
  sr.write(srStand);
  Serial.println();
  Serial.println("Stopped. Motors off, legs back to stand.  (Tuned values are kept until restart.)");
  Serial.println("Wheels spun the wrong way?  -> flip motorSign.   Legs leveled the wrong way? -> flip rollLegSign.");
}

static void printCheckMenu() {
  Serial.println();
  Serial.println("CHECK MODE:  i = IMU (10 s)   m = motor sequence");
  Serial.println("             w/a/s/d = motors forward / spin left / back / spin right (again or space = stop)");
  Serial.println("             f = LEFT fwd on/off    g = LEFT rev on/off");
  Serial.println("             h = RIGHT fwd on/off   j = RIGHT rev on/off   0 = stop all motors");
  Serial.println("             l = LEFT servo   r = RIGHT servo   e = both servos");
  Serial.println("             t = type servo angles by hand");
  Serial.println("             b = LIVE balance test in the air (wheels + legs react to tilt)");
  Serial.println("             x or ESC = restart (back to the mode menu)");
  Serial.println("MODES:       1 = CHECK   2 = BALANCE   3 = DRIVE   4 = WIFI   (type the number any time)");
}

// ---------- switch modes from the terminal: just type 1, 2, 3 or 4 ----------
// The chosen mode survives the restart in RTC memory, so the menu is skipped.
#define MODE_MAGIC 0xB0075EEDu
RTC_NOINIT_ATTR static uint32_t nextModeMagic;
RTC_NOINIT_ATTR static int nextMode;

static void switchToMode(int m) {
  stopToggles();
  stopBothMotors();
  nextModeMagic = MODE_MAGIC;
  nextMode = m;
  Serial.println();
  Serial.print("Switching to mode "); Serial.print(m); Serial.println(" ...");
  delay(200);
  ESP.restart();
}

// ESC = back to the main menu (restart without a saved mode)
static void goToMenu() {
  stopToggles();
  stopBothMotors();
  Serial.println();
  Serial.println("ESC -> restarting to the mode menu...");
  delay(200);
  ESP.restart();
}

// feed every received key through this; returns true if it was a mode key (1-4) or ESC
static bool handleModeKey(char k) {
  if (k == 27) { goToMenu(); return true; }
  if (k >= '1' && k <= '4') { switchToMode(k - '0'); return true; }
  return false;
}

static void checkLoop() {
  if (!Serial.available()) { delay(10); return; }
  char k = tolower(Serial.read());
  if (handleModeKey(k)) return;
  switch (k) {
    case 'i': checkImu();    printCheckMenu(); break;
    case 'm': stopToggles(); checkMotors(); printCheckMenu(); break;
    case 'f': toggleMotor(0,  1); break;
    case 'g': toggleMotor(0, -1); break;
    case 'h': toggleMotor(1,  1); break;
    case 'j': toggleMotor(1, -1); break;
    case '0': stopToggles(); Serial.println("All motors stopped."); break;
    case 'w': case 'a': case 's': case 'd': case ' ': wasdMotors(k); break;
    case 'e': checkServos(); printCheckMenu(); break;
    case 't': servoAngleMode(); printCheckMenu(); break;
    case 'b': stopToggles(); liveBalanceTest(); printCheckMenu(); break;
    case 'l': checkLeftServo();  printCheckMenu(); break;
    case 'r': checkRightServo(); printCheckMenu(); break;
    case 'x':
      stopToggles();
      Serial.println("Restarting -> mode menu...");
      stopBothMotors();
      delay(200);
      ESP.restart();
      break;
    default: break;   // ignore Enter / other keys
  }
}

// ---------- mode selection + calibration ----------
enum RunMode { MODE_CHECK = 1, MODE_BALANCE = 2, MODE_DRIVE = 3, MODE_WIFI = 4 };
static RunMode runMode = MODE_BALANCE;

static const u8 LEDPIN = 2;               // blue LED on the ESP32 board
static const float calMaxDiff = 12.0f;    // reject a calibration this far from the default (robot not upright)
static const u32 calSettleMs  = 2000;     // LED on, time to steady your hands before measuring
static const u32 calMeasureMs = 6000;     // LED on, measuring time (averaged)
static const bool useCalibration = false; // true = hand-held calibration at start-up
static const float trimStep = 0.1f;       // + / - keys change the balance target by this (deg)

static void waitBootRelease() {
  while (digitalRead(BOOTPIN) == LOW) delay(10);
  delay(30);
}

// wait for Enter in the Serial Monitor, or a press of the BOOT button
static bool otaReady = false;   // set once WiFi mode is running
static void otaPoll();          // defined with the WiFi code
static void waitConfirm() {
  flushSerialInput();
  waitBootRelease();
  while (true) {
    otaPoll();
    if (digitalRead(BOOTPIN) == LOW) { waitBootRelease(); return; }
    if (Serial.available()) {
      char c = Serial.read();
      if (c == '\r' || c == '\n') { delay(20); flushSerialInput(); return; }
      if (c == 'q' || c == 'Q' || c == 27) {   // back to the mode menu (q or ESC)
        stopBothMotors();
        Serial.println("Restarting -> mode menu...");
        delay(200);
        ESP.restart();
      }
    }
    delay(10);
  }
}

static RunMode selectMode() {
  pinMode(BOOTPIN, INPUT_PULLUP);
  if (nextModeMagic == MODE_MAGIC && nextMode >= 1 && nextMode <= 4) {
    nextModeMagic = 0;                       // use it once
    Serial.println();
    Serial.print("================ WHEELY ================  mode "); Serial.println(nextMode);
    return (RunMode)nextMode;
  }
  Serial.println();
  Serial.println("================ WHEELY ================");
  Serial.println("Select a mode (type the number):");
  Serial.println("  1 = CHECK    test IMU, motors, servos");
  Serial.println("  2 = BALANCE  balance in place");
  Serial.println("  3 = DRIVE    balance and drive");
  Serial.println("  4 = WIFI     balance and drive from your phone / laptop browser");
  Serial.println("(No laptop? Short-press BOOT = BALANCE, hold BOOT 2 s = WIFI.)");
  Serial.println("Later, type 1 / 2 / 3 / 4 any time to switch mode.");
  flushSerialInput();
  while (true) {
    if (digitalRead(BOOTPIN) == LOW) {
      u32 t0 = millis();
      while (digitalRead(BOOTPIN) == LOW) {
        if (millis() - t0 > 2000) { digitalWrite(2, HIGH); }   // LED on = WIFI selected
        delay(10);
      }
      digitalWrite(2, LOW);
      delay(30);
      return (millis() - t0 > 2000) ? MODE_WIFI : MODE_BALANCE;
    }
    if (Serial.available()) {
      char c = Serial.read();
      if (c == '4') return MODE_WIFI;
      if (c == '1') return MODE_CHECK;
      if (c == '2') return MODE_BALANCE;
      if (c == '3') return MODE_DRIVE;
    }
    delay(10);
  }
}

static void setLegs(bool crouch) {
  leftLegState = crouch;
  rightLegState = crouch;
  sl.write(crouch ? slCrouch : slStand);
  sr.write(crouch ? srCrouch : srStand);
}

// stand taller (d = +1) or shorter (d = -1) by 1 degree; both legs mirrored
static void stepStandHeight(int d) {
  slStand = clampi(slStand - d, slExtend, slCrouch);
  srStand = clampi(srStand + d, srCrouch, srExtend);
  if (!leftLegState)  sl.write(slStand);
  if (!rightLegState) sr.write(srStand);
  Serial.println();
  Serial.print("Stand angles: LEFT = "); Serial.print(slStand);
  Serial.print("   RIGHT = "); Serial.println(srStand);
}

// put the legs in one pose and record the pitch where the robot balances in that pose
static void calibratePose(bool crouch) {
  BalanceTune& tune = crouch ? crouchingTune : standingTune;
  const char* name = crouch ? "CROUCH" : "STAND";
  setLegs(crouch);
  delay(600);
  if (!imuDetected) { Serial.println("IMU not detected - using the default target."); return; }
  Serial.println();
  Serial.print("CALIBRATE "); Serial.print(name);
  Serial.println(": hold the robot upright at its balance point,");
  Serial.println("   then press Enter (or BOOT). Keep it still while the blue LED is on.  (q or ESC = menu)");
  waitConfirm();
  digitalWrite(LEDPIN, HIGH);
  Serial.println("   LED on - hold still...");
  delay(calSettleMs);                     // time to settle your hands
  float sum = 0; int n = 0;
  u32 t0 = millis();
  while (millis() - t0 < calMeasureMs) {
    float p = bno.getVector(Adafruit_BNO055::VECTOR_EULER).y();
    if (!isnan(p)) { sum += p; n++; }
    delay(20);
  }
  digitalWrite(LEDPIN, LOW);
  if (n == 0) { Serial.println("No IMU data - using the default target."); return; }
  float measured = sum / n;
  if (fabsf(measured - tune.targetPitch) > calMaxDiff) {
    Serial.print("Pitch "); Serial.print(measured, 2);
    Serial.println(" is too far from upright - calibration skipped, using the default.");
    return;
  }
  tune.targetPitch = measured;
  Serial.print(name); Serial.print(" balance target = "); Serial.println(measured, 2);
}

// =====================================================================
// WIFI CONTROL (mode 4)
// The robot makes its own WiFi network. Join it from a phone or laptop,
// then open http://192.168.4.1 in the browser.
// =====================================================================
static const char* WIFI_SSID = "WHEELY";
static const char* WIFI_PASS = "wheely123";      // at least 8 characters
static const u32 wifiTimeoutMs = 500;            // no command for this long -> stop driving
static const char* OTA_HOSTNAME = "wheely";
static const char* OTA_PASS = "wheelyota";       // must match --auth in platformio.ini

static WebServer web(80);
static float wifiDrive = 0.0f;                   // -1..1, + = forward
static float wifiTurn = 0.0f;                    // -1..1, + = right
static u32 wifiLastCmdMs = 0;
static float statusPitch = 0.0f, statusTarget = 0.0f;
static bool statusFallen = false;

static const char WIFI_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>WHEELY</title>
<style>
 body{margin:0;font-family:system-ui,sans-serif;background:#111;color:#eee;text-align:center;
      user-select:none;-webkit-user-select:none;touch-action:none}
 h1{font-size:20px;margin:10px 0 2px}
 #st{font-size:14px;color:#9c9;margin-bottom:8px}
 #pad{width:260px;height:260px;border-radius:50%;background:#222;border:2px solid #444;
      margin:10px auto;position:relative}
 #knob{width:80px;height:80px;border-radius:50%;background:#4a8;position:absolute;
       left:90px;top:90px}
 .row{margin:8px 0}
 button{font-size:16px;padding:12px 16px;margin:4px;border:0;border-radius:10px;background:#333;color:#eee}
 button:active{background:#4a8}
 #stop{background:#a33;width:140px}
 .hint{font-size:12px;color:#888}
</style></head><body>
<h1>WHEELY</h1>
<div id="st">connecting...</div>
<div id="pad"><div id="knob"></div></div>
<div class="row"><button onclick="go('/stand')">Stand</button><button onclick="go('/crouch')">Crouch</button></div>
<div class="row"><button onclick="go('/trim?v=-0.1')">Target &minus;0.1</button><button onclick="go('/trim?v=0.1')">Target +0.1</button></div>
<div class="row"><button id="stop" onclick="x=0;y=0;place(0,0);send()">STOP</button></div>
<div class="hint">Tuning (applies to the current pose)</div>
<div class="row">kp <b id="kp">-</b> <button onclick="go('/tune?k=kp&v=-1')">&minus;</button><button onclick="go('/tune?k=kp&v=1')">+</button></div>
<div class="row">ki <b id="ki">-</b> <button onclick="go('/tune?k=ki&v=-1')">&minus;</button><button onclick="go('/tune?k=ki&v=1')">+</button></div>
<div class="row">kd <b id="kd">-</b> <button onclick="go('/tune?k=kd&v=-1')">&minus;</button><button onclick="go('/tune?k=kd&v=1')">+</button></div>
<div class="row">Stand height L <b id="sl">-</b> R <b id="sr">-</b> <button onclick="go('/height?v=-1')">Shorter</button><button onclick="go('/height?v=1')">Taller</button></div>
<div class="hint">Drag the green knob, or use W A S D on a keyboard.</div>
<script>
let x=0,y=0,drag=false,keys={};
const pad=document.getElementById('pad'),knob=document.getElementById('knob'),R=130,K=40;
function place(nx,ny){knob.style.left=(R-K+nx*(R-K))+'px';knob.style.top=(R-K-ny*(R-K))+'px';}
function fromEvent(e){const r=pad.getBoundingClientRect();
 let dx=(e.clientX-r.left-R)/(R-K),dy=-(e.clientY-r.top-R)/(R-K);
 const m=Math.hypot(dx,dy);if(m>1){dx/=m;dy/=m;}x=dx;y=dy;place(x,y);}
pad.addEventListener('pointerdown',e=>{drag=true;pad.setPointerCapture(e.pointerId);fromEvent(e);});
pad.addEventListener('pointermove',e=>{if(drag)fromEvent(e);});
function release(){drag=false;x=0;y=0;place(0,0);send();}
pad.addEventListener('pointerup',release);pad.addEventListener('pointercancel',release);
document.addEventListener('keydown',e=>{keys[e.key.toLowerCase()]=1;fromKeys();});
document.addEventListener('keyup',e=>{keys[e.key.toLowerCase()]=0;fromKeys();});
function fromKeys(){if(drag)return;y=(keys.w?0.6:0)-(keys.s?0.6:0);x=(keys.d?0.6:0)-(keys.a?0.6:0);place(x,y);}
function go(u){fetch(u).catch(()=>{});}
function send(){go('/c?d='+y.toFixed(2)+'&t='+x.toFixed(2));}
setInterval(()=>{if(drag||x||y)send();},100);
setInterval(()=>{fetch('/status').then(r=>r.json()).then(s=>{
 document.getElementById('st').textContent=(s.fallen?'FALLEN  ':'')+s.pose+'   pitch '+s.pitch.toFixed(1)+'   target '+s.target.toFixed(2);
 document.getElementById('kp').textContent=s.kp.toFixed(1);
 document.getElementById('ki').textContent=s.ki.toFixed(2);
 document.getElementById('kd').textContent=s.kd.toFixed(2);
 document.getElementById('sl').textContent=s.sl;
 document.getElementById('sr').textContent=s.sr;
}).catch(()=>{document.getElementById('st').textContent='no connection';});},500);
</script></body></html>)HTML";

static void wifiSetup() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  delay(100);

  web.on("/", []() { web.send_P(200, "text/html", WIFI_PAGE); });

  web.on("/c", []() {   // drive command: d = forward/back, t = turn, both -1..1
    wifiDrive = clampf(web.arg("d").toFloat(), -1.0f, 1.0f);
    wifiTurn  = clampf(web.arg("t").toFloat(), -1.0f, 1.0f);
    wifiLastCmdMs = millis();
    web.send(200, "text/plain", "ok");
  });

  web.on("/stand", []() {
    setLegs(false); resetPid();
    Serial.println(">> STAND (wifi)");
    web.send(200, "text/plain", "ok");
  });

  web.on("/crouch", []() {
    setLegs(true); resetPid();
    Serial.println(">> CROUCH (wifi)");
    web.send(200, "text/plain", "ok");
  });

  web.on("/trim", []() {   // nudge the balance target of the current pose
    BalanceTune& t = (leftLegState && rightLegState) ? crouchingTune : standingTune;
    t.targetPitch += clampf(web.arg("v").toFloat(), -1.0f, 1.0f);
    Serial.print(">> "); Serial.print(t.name); Serial.print(" target = "); Serial.println(t.targetPitch, 2);
    web.send(200, "text/plain", "ok");
  });

  web.on("/tune", []() {   // kp / ki / kd up or down one step for the current pose
    BalanceTune& t = (leftLegState && rightLegState) ? crouchingTune : standingTune;
    String k = web.arg("k");
    float dir = (web.arg("v").toFloat() >= 0.0f) ? 1.0f : -1.0f;
    if (k == "kp") t.kp = max(0.0f, t.kp + dir * 1.0f);
    else if (k == "ki") t.ki = max(0.0f, t.ki + dir * 0.1f);
    else if (k == "kd") t.kd = max(0.0f, t.kd + dir * 0.02f);
    balanceIntegral = 0.0f;
    Serial.print(">> "); Serial.print(t.name);
    Serial.print(" kp "); Serial.print(t.kp, 1);
    Serial.print(" ki "); Serial.print(t.ki, 2);
    Serial.print(" kd "); Serial.println(t.kd, 2);
    web.send(200, "text/plain", "ok");
  });

  web.on("/height", []() {   // stand taller (+1) / shorter (-1)
    stepStandHeight(web.arg("v").toFloat() >= 0.0f ? 1 : -1);
    web.send(200, "text/plain", "ok");
  });

  web.on("/status", []() {
    BalanceTune& t = (leftLegState && rightLegState) ? crouchingTune : standingTune;
    char json[220];
    snprintf(json, sizeof(json),
             "{\"pitch\":%.2f,\"target\":%.2f,\"pose\":\"%s\",\"fallen\":%s,"
             "\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.3f,\"sl\":%d,\"sr\":%d}",
             statusPitch, statusTarget, (leftLegState && rightLegState) ? "crouch" : "stand",
             statusFallen ? "true" : "false", t.kp, t.ki, t.kd, slStand, srStand);
    web.send(200, "application/json", json);
  });

  web.begin();

  // over-the-air code updates (upload from PlatformIO over this WiFi)
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() {
    stopBothMotors();                      // never balance while flashing
    Serial.println("OTA: update starting - motors OFF");
  });
  ArduinoOTA.onEnd([]() { Serial.println("OTA: done, restarting"); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.print("OTA error "); Serial.println((int)e); });
  ArduinoOTA.begin();
  otaReady = true;

  Serial.println();
  Serial.print("WIFI: join network \""); Serial.print(WIFI_SSID);
  Serial.print("\" (password "); Serial.print(WIFI_PASS); Serial.println(")");
  Serial.print("      then open http://"); Serial.println(WiFi.softAPIP());
  Serial.println("      code updates: PlatformIO env 'wheely_ota' (laptop on the WHEELY WiFi)");
}

static void otaPoll() { if (otaReady) { web.handleClient(); ArduinoOTA.handle(); } }

void setup() {
  Serial.begin(115200);
  Wire.begin(SDAPIN, SCLPIN);

  imuDetected = bno.begin();
  if (!imuDetected) {
    Serial.println("BNO055 NOT DETECTED");
  }

  delay(500);
  bno.setExtCrystalUse(true);
  delay(100);

  // start standing
  targetPitchDeg = standingTune.targetPitch;
  posState = true;
  pitchFiltered = targetPitchDeg;
  resetPid();

  // servo setup
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  sl.setPeriodHertz(50);
  sr.setPeriodHertz(50);

  sl.attach(SLPIN, 500, 2400);
  sr.attach(SRPIN, 500, 2400);

  sl.write(slStand);
  sr.write(srStand);

  // motor setup
  pinMode(AIN1PIN, OUTPUT);
  pinMode(AIN2PIN, OUTPUT);
  pinMode(BIN1PIN, OUTPUT);
  pinMode(BIN2PIN, OUTPUT);
  pinMode(STBYPIN, OUTPUT);

  digitalWrite(STBYPIN, HIGH);

  ledcSetup(pwmaCh, pwmFreq, pwmRes);
  ledcSetup(pwmbCh, pwmFreq, pwmRes);

  ledcAttachPin(PWMAPIN, pwmaCh);
  ledcAttachPin(PWMBPIN, pwmbCh);

  stopBothMotors();

  pinMode(LEDPIN, OUTPUT);
  digitalWrite(LEDPIN, LOW);

  // mode menu (waits for a choice)
  runMode = selectMode();
  checkMode = (runMode == MODE_CHECK);
  if (checkMode) {
    Serial.println();
    Serial.println("########## CHECK MODE ##########");
    Serial.println("Motors stay off unless a test runs them.");
    printCheckMenu();
    return;   // loop() handles the i / m / s / r keys
  }

  Serial.println();
  Serial.println(runMode == MODE_DRIVE ? "########## DRIVE MODE ##########" :
                 runMode == MODE_WIFI  ? "########## WIFI MODE ##########"  : "########## BALANCE MODE ##########");
  if (runMode == MODE_WIFI) wifiSetup();

  // calibrate both poses, then go back to standing
  // (off: the fixed targets 4.45 / 2.35 balanced better than hand-held calibration;
  //  use the + / - keys while balancing to fine-tune instead)
  if (useCalibration) {
    calibratePose(false);   // stand
    calibratePose(true);    // crouch
  }
  setLegs(false);
  delay(600);
  Serial.println();
  Serial.print("Targets: stand = "); Serial.print(standingTune.targetPitch, 2);
  Serial.print("   crouch = "); Serial.println(crouchingTune.targetPitch, 2);
  Serial.println("Hold the robot upright, press Enter (or BOOT) to start balancing, then let go gently.");
  waitConfirm();

  targetPitchDeg = standingTune.targetPitch;
  pitchFiltered = bno.getVector(Adafruit_BNO055::VECTOR_EULER).y();
  lastCrouchingMode = false;
  resetPid();

  if (runMode == MODE_WIFI) {
    Serial.println("WIFI: drive from the browser page. q or ESC = menu");
  } else if (runMode == MODE_DRIVE) {
    BP32.setup(&onConnected, &onDisconnected);
    Serial.println("DRIVE: hold w/s = forward/back, a/d = turn, space = stop, c = stand/crouch (BOOT also toggles), + / - = nudge target, ] / [ = stand taller / shorter, q or ESC = menu");
  } else {
    Serial.println("BALANCE: c (or BOOT) = toggle stand/crouch, + / - = nudge balance target, ] / [ = stand taller / shorter, q or ESC = back to the mode menu");
  }

  Serial.println("Tune: u/j kp  i/k ki  o/l kd  +/- target  v show  |  Modes: 1 check 2 balance 3 drive 4 wifi");

  lastUs = micros();
  Serial.println("Balancing.");
}

// one line that rewrites itself in place (no scrolling) while you tune
static void printTuneLine(const BalanceTune& t) {
  char line[96];
  snprintf(line, sizeof(line), "\r[%s] kp %.1f | ki %.2f | kd %.2f | target %.2f    ",
           t.name, t.kp, t.ki, t.kd, t.targetPitch);
  Serial.print(line);
}

// ---------- clean status table for the Serial Monitor ----------
static void printStatusRow(const char* mode, float pitch, float target, float error,
                           float out, int pwm, float drive, float turn, float yaw, bool fallen) {
  static int rows = 0;
  char line[120];
  if (rows % 20 == 0) {
    Serial.println();
    Serial.println("  MODE      |  PITCH | TARGET |  ERROR |   OUT | PWM | DRIVE |  TURN |   YAW | STATE");
    Serial.println("  ----------+--------+--------+--------+-------+-----+-------+-------+-------+-------");
  }
  rows++;
  snprintf(line, sizeof(line), "  %-9s | %6.2f | %6.2f | %6.2f | %5.0f | %3d | %5.2f | %5.2f | %5.1f | %s",
           mode, pitch, target, error, out, pwm, drive, turn, yaw, fallen ? "FALLEN" : "ok");
  Serial.println(line);
}

void loop() {
  if (checkMode) {
    checkLoop();
    return;
  }

  if (runMode == MODE_DRIVE) BP32.update();
  if (runMode == MODE_WIFI) { web.handleClient(); ArduinoOTA.handle(); }

  u32 nowUs = micros();
  float dt = (nowUs - lastUs) / 1000000.0f;
  lastUs = nowUs;

  if (dt < 0.001f) dt = 0.001f;
  if (dt > 0.030f) dt = 0.030f;

  // read imu
  imu::Vector<3> euler = bno.getVector(Adafruit_BNO055::VECTOR_EULER);

  float rawPitch = euler.y();
  float yaw = euler.x();

  // smooth the pitch a little
  pitchFiltered = 0.80f * pitchFiltered + 0.20f * rawPitch;
  float pitch = pitchFiltered;

  float driveCmd = 0.0f;
  float turnCmd = 0.0f;

  // controller buttons and sticks
  if (runMode == MODE_DRIVE && readController(xboxCtrl)) {
    // both crouch
    if (xboxCtrl.b && !lastB) {
      sl.write(slCrouch);
      sr.write(srCrouch);
      leftLegState = true;
      rightLegState = true;
      resetPid();
    }

    // both stand
    if (xboxCtrl.a && !lastA) {
      sl.write(slStand);
      sr.write(srStand);
      leftLegState = false;
      rightLegState = false;
      resetPid();
    }

    // left leg toggle
    if (xboxCtrl.x && !lastX) {
      leftLegState = !leftLegState;
      sl.write(leftLegState ? slCrouch : slStand);
      resetPid();
    }

    // right leg toggle
    if (xboxCtrl.y && !lastY) {
      rightLegState = !rightLegState;
      sr.write(rightLegState ? srCrouch : srStand);
      resetPid();
    }

    // left stick vertical:
    // push up = forward, pull down = backward
    driveCmd = -xboxCtrl.leftY;

    // left stick horizontal:
    // left = turn left, right = turn right
    turnCmd = xboxCtrl.leftX;

    lastA = xboxCtrl.a;
    lastB = xboxCtrl.b;
    lastX = xboxCtrl.x;
    lastY = xboxCtrl.y;
  } else {
    driveCmd = 0.0f;
    turnCmd = 0.0f;

    lastA = false;
    lastB = false;
    lastX = false;
    lastY = false;
  }

  // ---- keyboard control over USB (Serial Monitor) ----
  // HOLD w/s = forward/back, HOLD a/d = turn left/right, space = stop
  // c (or the BOOT button) = toggle stand/crouch
  // Holding a key repeats it; the command stops ~0.6 s after you let go.
  static const float kbDriveAmount = 0.6f;   // 0..1, like pushing the stick 60%
  static const float kbTurnAmount  = 0.6f;
  static const u32   kbHoldMs      = 600;
  static float kbDrive = 0.0f, kbTurn = 0.0f;
  static u32 kbDriveMs = 0, kbTurnMs = 0;
  bool serialC = false;
  while (Serial.available()) {
    char k = tolower(Serial.read());
    if (handleModeKey(k)) continue;
    if (k == 'w')      { kbDrive =  kbDriveAmount; kbDriveMs = millis(); }
    else if (k == 's') { kbDrive = -kbDriveAmount; kbDriveMs = millis(); }
    else if (k == 'a') { kbTurn  = -kbTurnAmount;  kbTurnMs  = millis(); }
    else if (k == 'd') { kbTurn  =  kbTurnAmount;  kbTurnMs  = millis(); }
    else if (k == ' ') { kbDriveMs = 0; kbTurnMs = 0; }
    else if (k == 'c') { serialC = true; }
    else if (strchr("ujikolv", k)) {   // live PID tuning for the current pose
      BalanceTune& t = (leftLegState && rightLegState) ? crouchingTune : standingTune;
      if (k == 'u') t.kp += 1.0f;
      if (k == 'j') t.kp = max(0.0f, t.kp - 1.0f);
      if (k == 'i') t.ki += 0.1f;
      if (k == 'k') t.ki = max(0.0f, t.ki - 0.1f);
      if (k == 'o') t.kd += 0.02f;
      if (k == 'l') t.kd = max(0.0f, t.kd - 0.02f);
      if (k != 'v') { balanceIntegral = 0.0f; }   // fresh start for the I term after a change
      printTuneLine(t);
    }
    else if (k == ']' || k == '[') {            // stand taller (]) / shorter ([), 1 degree per press
      stepStandHeight((k == ']') ? 1 : -1);
    }
    else if (k == '+' || k == '=' || k == '-' || k == '_') {   // live trim of the balance target
      BalanceTune& t = (leftLegState && rightLegState) ? crouchingTune : standingTune;
      t.targetPitch += (k == '+' || k == '=') ? trimStep : -trimStep;
      printTuneLine(t);
    }
    else if (k == 'q') {                       // back to the mode menu
      stopBothMotors();
      Serial.println();
      Serial.println("Motors off. Restarting -> mode menu...");
      delay(200);
      ESP.restart();
    }
  }
  if (runMode == MODE_WIFI && millis() - wifiLastCmdMs < wifiTimeoutMs) {
    driveCmd = wifiDrive;
    turnCmd  = wifiTurn;
  }
  if (runMode == MODE_DRIVE) {               // balance mode ignores driving keys
    if (kbDriveMs && millis() - kbDriveMs < kbHoldMs) driveCmd = kbDrive;
    if (kbTurnMs  && millis() - kbTurnMs  < kbHoldMs) turnCmd  = kbTurn;
  }

  // stand/crouch toggle without a controller:
  // press the BOOT button on the ESP32, or type 'c' in the Serial Monitor
  {
    static bool lastBoot = false;
    static u32 lastToggleMs = 0;
    bool bootNow = (digitalRead(BOOTPIN) == LOW);
    if (((bootNow && !lastBoot) || serialC) && millis() - lastToggleMs > 400) {
      lastToggleMs = millis();
      bool crouchNow = !(leftLegState && rightLegState);
      setLegs(crouchNow);
      resetPid();
      Serial.println(crouchNow ? ">> CROUCH" : ">> STAND");
    }
    lastBoot = bootNow;
  }

  // crouching mode is when both legs are crouched
  bool crouchingMode = leftLegState && rightLegState;
  posState = !crouchingMode;

  if (crouchingMode != lastCrouchingMode) {
    resetPid();
    lastCrouchingMode = crouchingMode;
  }

  BalanceTune& tune = crouchingMode ? crouchingTune : standingTune;

  balanceKp = tune.kp;
  balanceKi = tune.ki;
  balanceKd = tune.kd;

  // push/drift recovery
  float baseError = pitch - tune.targetPitch;

  if (fabsf(lastMotorOut) > 25.0f && fabsf(baseError) < 4.0f && fabsf(driveCmd) < 0.15f) {
    driftBrakeBias += tune.driftBrakeSign * lastMotorOut * tune.driftBrakeK * dt;
    driftBrakeBias = clampf(driftBrakeBias, -tune.driftBrakeMax, tune.driftBrakeMax);
  } else {
    driftBrakeBias = moveTowardZero(driftBrakeBias, tune.driftBrakeDecay * dt);
  }

  // continual forward/backward movement
  float wantedDriveLean = tune.driveLeanSign * driveCmd * tune.maxDriveLeanDeg;
  driveLeanBias = moveToward(driveLeanBias, wantedDriveLean, tune.driveResponse * dt);

  targetPitchDeg = tune.targetPitch + driftBrakeBias + driveLeanBias;

  statusPitch = pitch;
  statusTarget = targetPitchDeg;
  statusFallen = fabsf(pitch - targetPitchDeg) > tune.fallAngle;

  // stop if it falls too far
  if (fabsf(pitch - targetPitchDeg) > tune.fallAngle) {
    stopBothMotors();
    resetPid();

    if (runMode != MODE_DRIVE && millis() - lastPrintMs > 250) {   // no table in DRIVE mode
      lastPrintMs = millis();
      printStatusRow(tune.name, pitch, targetPitchDeg, pitch - targetPitchDeg, 0, 0,
                     0, 0, yaw, true);
    }

    return;
  }

  // main pid
  float error = pitch - targetPitchDeg;

  balanceIntegral += error * dt;
  balanceIntegral = clampf(balanceIntegral, -20.0f, 20.0f);

  float derivative = (error - balancePrevErr) / dt;
  balancePrevErr = error;

  derivative = clampf(derivative, -250.0f, 250.0f);

  float pid =
      (balanceKp * error) +
      (balanceKi * balanceIntegral) +
      (balanceKd * derivative);

  float motorOut = motorSign * pid;
  lastMotorOut = motorOut;

  int basePwm = makeMotorPwm(motorOut);

  // continual left/right turning
  float wantedTurnOut = tune.turnSign * turnCmd * tune.maxTurnOut;
  turnOutFiltered = moveToward(turnOutFiltered, wantedTurnOut, tune.turnResponse * dt);

  float leftMotorOut = motorOut + turnOutFiltered;
  float rightMotorOut = motorOut - turnOutFiltered;

  driveMotorSigned(0, leftMotorOut);
  driveMotorSigned(1, rightMotorOut);

  // status table (every 200 ms, header every 20 rows)
  if (runMode != MODE_DRIVE && millis() - lastPrintMs > 200) {     // no table in DRIVE mode
    lastPrintMs = millis();
    printStatusRow(tune.name, pitch, targetPitchDeg, error, motorOut, basePwm,
                   driveCmd, turnCmd, yaw, false);
  }
}
