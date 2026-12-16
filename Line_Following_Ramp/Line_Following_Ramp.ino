// ------ Include Library ------ 
#include <LiquidCrystal.h>
#include <Wire.h>

// ---------- Motor driver ----------
const int ENA = 3;
const int ENB = 11;
const int IN1 = A3;
const int IN2 = A2;
const int IN3 = A1;
const int IN4 = 12;

// ---------- LCD ----------
const int rs = 8, en = 9, d4 = 4, d5 = 5, d6 = 6, d7 = 7;
LiquidCrystal lcd(rs, en, d4, d5, d6, d7);

// ---------- IR sensors (digital outputs) ----------
const int leftIR  = 13;
const int rightIR = 2;
#define BLACK HIGH

// ---------- Driving parameters (tune these) ----------
const int   baseSpeed  = 170;     // speed on straights
const int   minSpeed   = 110;     // forward speed during the sharpest turn
const int   turnGain   = 130;     // how hard the wheels differ at full steer
const float steerStep  = 0.10;    // steering ramp per 10 ms when a sensor sees black
const float steerDecay = 0.90;    // steering fades per 10 ms when both see white
const float minKick    = 0.2;     // minimum steering when a sensor first sees black
const int   rampBoost  = 85;      // extra power uphill
const float UPHILL_BOOST_ANGLE = 3.0;  // deg: boost starts as soon as the car tilts this much

// ---------- T-junction (finish) detection ----------
const unsigned long finishConfirmedTime = 40;
const unsigned long finishEnabledTime   = 1000;

// ---------- MPU6050 / ramp settings (tune these) ----------
const int   MPU_ADDR        = 0x68;
#define FORWARD_AXIS 1              // 0 = MPU X arrow points forward, 1 = Y arrow points forward
const int   RAMP_SIGN       = -1;   // flip between 1 and -1 so uphill reads POSITIVE
const float RAMP_ON_ANGLE   = 8.0;  // deg: above this = on the ramp
const float RAMP_TOP_ANGLE  = 4.0;  // deg: below this (after climbing) = reached the top
const unsigned long RAMP_CONFIRM = 250;  // ms the angle must hold to count
const unsigned long TOP_STOP_TIME = 4000; // ms to wait at the top
const int   spinSpeed       = 200;  // motor power while spinning (raise if it just buzzes)
const unsigned long SPIN_TIMEOUT = 6000; // ms: give up spinning after this (safety)
const float SPIN_TARGET     = 345.0; // deg: stop a bit early because the car coasts (tune)
const float pitchFilter     = 0.10; // 0..1, smaller = smoother but slower

// ---------- State ----------
enum RunState  { FOLLOW, TOP_STOP, SPIN, FINISHED };
enum RampPhase { FLAT, CLIMBING, RAMP_DONE };
RunState  state = FOLLOW;
RampPhase rampPhase = FLAT;

float steer = 0;
unsigned long lastSteerUpdate = 0;
unsigned long lastLcdUpdate = 0;
unsigned long startTime = 0;

float finishTime = 0;
unsigned long bothBlackSince = 0;
bool finishEnabled = false;

float pitch = 0;               // filtered ramp angle, deg (positive = uphill)
float pitchOffset = 0;         // mounting tilt measured at power-up
float gyroZBias = 0;
float rampAngle = 0;           // measured ramp angle (average while climbing)
float rampAngleSum = 0;
long  rampAngleSamples = 0;
unsigned long rampCondSince = 0;   // when the current ramp condition started
unsigned long topStopStart = 0;
unsigned long spinStart = 0;
float spinAngle = 0;
unsigned long lastImuMicros = 0;
bool imuOk = false;            // false = MPU6050 not answering (check wiring)

// ---------- MPU6050 helpers ----------
void mpuWrite(byte reg, byte val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t read16() {
  int16_t hi = Wire.read();
  int16_t lo = Wire.read();
  return (hi << 8) | lo;
}

// Returns raw accel pitch (deg) and gyro Z rate (deg/s)
void readImu(float &accPitch, float &gyroZ) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) { imuOk = false; return; }
  Wire.requestFrom(MPU_ADDR, 14);
  if (Wire.available() < 14) { imuOk = false; return; }   // read failed
  imuOk = true;

  float ax = read16();
  float ay = read16();
  float az = read16();
  read16();                              // temperature (unused)
  read16();                              // gyro X
  read16();                              // gyro Y
  float gz = read16();

#if FORWARD_AXIS == 0
  accPitch = atan2(ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
#else
  accPitch = atan2(ay, sqrt(ax * ax + az * az)) * 180.0 / PI;
#endif
  gyroZ = gz / 131.0;                    // +-250 deg/s range
}

void setupImu() {
  Wire.begin();
  Wire.setWireTimeout(3000, true);       // don't freeze if motor noise upsets I2C
  mpuWrite(0x6B, 0x00);                  // wake up
  mpuWrite(0x1A, 0x03);                  // low-pass filter ~44 Hz (cuts motor vibration)
  mpuWrite(0x1B, 0x00);                  // gyro +-250 deg/s
  mpuWrite(0x1C, 0x00);                  // accel +-2 g
  delay(500);

  // Calibrate: car must be still and on flat ground
  float pSum = 0, gSum = 0;
  const int N = 200;
  for (int i = 0; i < N; i++) {
    float p = 0, g = 0;
    readImu(p, g);
    pSum += p;
    gSum += g;
    delay(5);
  }
  pitchOffset = pSum / N;
  gyroZBias   = gSum / N;
  lastImuMicros = micros();
}

// ---------- Motor control ----------
void setMotor(int leftSpeed, int rightSpeed) {
  if (leftSpeed >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  }
  else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    leftSpeed = -leftSpeed;
  }
  analogWrite(ENB, constrain(leftSpeed, 0, 255));

  if (rightSpeed >= 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }
  else {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    rightSpeed = -rightSpeed;
  }
  analogWrite(ENA, constrain(rightSpeed, 0, 255));
}

// ---------- LCD helper: prints a full 16-char line (no leftovers) ----------
void lcdLine(int row, const char *text) {
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}

// ---------- Line following (one 10 ms step) ----------
void followLine(float t) {
  bool leftBlack  = (digitalRead(leftIR)  == BLACK);
  bool rightBlack = (digitalRead(rightIR) == BLACK);

  if (!leftBlack && !rightBlack && millis() - startTime >= finishEnabledTime) {
    finishEnabled = true;
  }

  if (leftBlack && rightBlack) {
    if (bothBlackSince == 0) bothBlackSince = millis();
    // Only finish AFTER the ramp is done (the ramp edge can look black to the sensors)
    if (finishEnabled && rampPhase == RAMP_DONE && millis() - bothBlackSince >= finishConfirmedTime) {
      state = FINISHED;
      finishTime = t;
      setMotor(0, 0);
      return;
    }
  } else {
    bothBlackSince = 0;
    if (leftBlack) {
      steer -= steerStep;
      if (steer > -minKick) steer = -minKick;
    } else if (rightBlack) {
      steer += steerStep;
      if (steer < minKick) steer = minKick;
    } else {
      steer *= steerDecay;
    }
  }

  steer = constrain(steer, -1.0, 1.0);

  // Uphill: full power straight away, and gentler steering so the inner wheel keeps pushing
  bool uphill = (pitch > UPHILL_BOOST_ANGLE) || (rampPhase == CLIMBING);

  float forward = baseSpeed - (baseSpeed - minSpeed) * fabs(steer);
  int   gain    = turnGain;
  if (uphill) {
    forward += rampBoost;
    gain = turnGain / 2;
  }

  int leftSpeed  = (int)(forward + steer * gain);
  int rightSpeed = (int)(forward - steer * gain);
  setMotor(leftSpeed, rightSpeed);
}

// ---------- Ramp detection (one 10 ms step, only while following) ----------
void checkRamp() {
  unsigned long now = millis();

  if (rampPhase == FLAT) {
    if (pitch > RAMP_ON_ANGLE) {
      if (rampCondSince == 0) rampCondSince = now;
      if (now - rampCondSince >= RAMP_CONFIRM) {
        rampPhase = CLIMBING;
        rampCondSince = 0;
      }
    } else {
      rampCondSince = 0;
    }
  }
  else if (rampPhase == CLIMBING) {
    if (pitch > RAMP_ON_ANGLE) {           // average the slope while on it
      rampAngleSum += pitch;
      rampAngleSamples++;
      rampAngle = rampAngleSum / rampAngleSamples;
    }
    if (pitch < RAMP_TOP_ANGLE) {          // level again = top reached
      if (rampCondSince == 0) rampCondSince = now;
      if (now - rampCondSince >= RAMP_CONFIRM / 2) {
        rampPhase = RAMP_DONE;             // only happens once
        state = TOP_STOP;
        topStopStart = now;
        setMotor(0, 0);
      }
    } else {
      rampCondSince = 0;
    }
  }
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(leftIR, INPUT);
  pinMode(rightIR, INPUT);

  setMotor(0, 0);
  lcd.begin(16, 2);
  lcdLine(0, "Calibrating...");
  lcdLine(1, "Keep still/flat");

  setupImu();

  if (!imuOk) {                          // MPU6050 not found: say so
    lcdLine(0, "MPU6050 ERROR");
    lcdLine(1, "Check SDA/SCL");
    delay(3000);
  }

  lcd.clear();
  startTime = millis();
}


void loop() {
  float t = (state == FINISHED) ? finishTime : (millis() - startTime) / 1000.0;

  // ---------- Control, every 10 ms ----------
  if (millis() - lastSteerUpdate >= 10) {
    lastSteerUpdate = millis();

    // IMU update
    unsigned long nowUs = micros();
    float dt = (nowUs - lastImuMicros) / 1000000.0;
    lastImuMicros = nowUs;

    float accPitch = pitchOffset, gz = gyroZBias;
    readImu(accPitch, gz);
    float rawPitch = (accPitch - pitchOffset) * RAMP_SIGN;
    pitch += pitchFilter * (rawPitch - pitch);
    gz -= gyroZBias;

    switch (state) {
      case FOLLOW:
        followLine(t);
        if (state == FOLLOW) checkRamp();
        break;

      case TOP_STOP:
        setMotor(0, 0);
        if (millis() - topStopStart >= TOP_STOP_TIME) {
          state = SPIN;
          spinAngle = 0;
          spinStart = millis();
        }
        break;

      case SPIN:
        spinAngle += gz * dt;                      // integrate gyro -> degrees turned
        if (fabs(spinAngle) >= SPIN_TARGET || millis() - spinStart >= SPIN_TIMEOUT) {
          setMotor(0, 0);
          steer = 0;
          bothBlackSince = 0;
          state = FOLLOW;                          // carry on to the finish
        } else {
          setMotor(spinSpeed, -spinSpeed);         // spin on the spot (clockwise)
        }
        break;

      case FINISHED:
        setMotor(0, 0);
        break;
    }
  }

  // ---------- LCD, 5 times per second ----------
  if (millis() - lastLcdUpdate >= 200) {
    lastLcdUpdate = millis();

    // Before/while climbing: live angle. After the ramp: the measured ramp angle.
    float shownAngle = (rampPhase == RAMP_DONE) ? rampAngle : pitch;

    const char *status = "";
    switch (state) {
      case FOLLOW:   status = (rampPhase == CLIMBING) ? "UP" : ""; break;
      case TOP_STOP: status = "TOP"; break;
      case SPIN:     status = "SPIN"; break;
      case FINISHED: status = "END"; break;
    }

    char tBuf[8], aBuf[8], line[24];
    dtostrf(t,          1, 1, tBuf);
    dtostrf(shownAngle, 1, 1, aBuf);

    if (imuOk) snprintf(line, sizeof(line), "Angle:%s deg", aBuf);
    else       snprintf(line, sizeof(line), "Angle: IMU ERR");
    lcdLine(0, line);
    snprintf(line, sizeof(line), "Time:%ss %s", tBuf, status);
    lcdLine(1, line);
  }
}
