// ------ Include Library ------
#include <LiquidCrystal.h>

// -------- Motor driver L298N --------
const int ENA = 3;
const int ENB = 11;
const int IN1 = A3;
const int IN2 = A2;
const int IN3 = A1;
const int IN4 = 12;

// ---------- LCD ----------
const int rs = 8, en = 9, d4 = 4, d5 = 5, d6 = 6, d7 = 7;
LiquidCrystal lcd(rs, en, d4, d5, d6, d7);

// --------- IR sensors ---------
const int leftIR   = 13;
const int centreIR = A4;
const int rightIR  = 2;
#define BLACK HIGH
#define CENTRE_BLACK LOW

// ---------- PID ----------
// Error is an integer position: -2 -1 0 +1 +2
//   -2 : left only            (line far left)
//   -1 : left + centre
//    0 : centre only          (centred)
//   +1 : centre + right
//   +2 : right only           (line far right)
float Kp = 0.3;              // error 2 -> steer 1.0 (full steer). Tune this first
float Ki = 0.0;              // leave at 0 until Kp and Kd work
float Kd = 0.1;              // damping - stops the "dancing" left/right
const float integralLimit = 2.0;

int   error     = 0;
int   lastError = 0;
float integral  = 0;

// ---------- Driving parameters ----------
const int baseSpeed = 100;   // speed on straights
const int minSpeed  = 80;   // forward speed during the sharpest turn
const int turnGain  = 200;   // how hard the wheels differ at full steer

// ---------- T-junction (finish) detection ----------
const unsigned long finishConfirmedTime = 40;    // ms: sensors must be black this long
const unsigned long finishEnabledTime   = 1000;  // ms: never finish in the first second

unsigned long lastPidUpdate = 0;
unsigned long lastLcdUpdate = 0;
unsigned long startTime = 0;

bool finished = false;
float finishTime = 0;
unsigned long bothBlackSince = 0;
bool finishEnabled = false;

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

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(leftIR, INPUT);
  pinMode(centreIR, INPUT);
  pinMode(rightIR, INPUT);

  lcd.begin(16, 2);
  lcd.print("Time:");
  lcd.setCursor(0, 1);
  lcd.print("LCR:");

  startTime = millis();
}

void loop() {
  // Time freezes once the finish line is detected
  float t = finished ? finishTime : (millis() - startTime) / 1000.0;

  bool leftBlack   = (digitalRead(leftIR)   == BLACK);
  bool centreBlack = (digitalRead(centreIR) == CENTRE_BLACK);
  bool rightBlack  = (digitalRead(rightIR)  == BLACK);

  // ---------- Line following (PID), updated every 10 ms ----------
  if (millis() - lastPidUpdate >= 10) {
    lastPidUpdate = millis();

    if (finished) {
      setMotor(0, 0);
    }
    else {
      // Enable finish detection once the car is on the track and the outer sensors see white
      if (!leftBlack && !rightBlack && millis() - startTime >= finishEnabledTime) {
        finishEnabled = true;
      }

      // ----- Finish: ALL three sensors black -----
      bool allBlack = leftBlack && centreBlack && rightBlack;

      if (allBlack) {
        if (bothBlackSince == 0) bothBlackSince = millis();

        if (finishEnabled && millis() - bothBlackSince >= finishConfirmedTime) {
          finished = true;
          finishTime = t;
          setMotor(0, 0);
          return;
        }
        // not confirmed yet (or not enabled): keep the previous error
        error = lastError;
      }
      else if (leftBlack && rightBlack) {
        // 1 0 1 : odd pattern, keep the previous error
        bothBlackSince = 0;
        error = lastError;
      }
      else {
        bothBlackSince = 0;

        // ----- 5-level position: -2 -1 0 1 2 -----
        if      ( leftBlack && !centreBlack && !rightBlack)  error = -2;   // L
        else if ( leftBlack &&  centreBlack && !rightBlack)  error = -1;   // L C
        else if (!leftBlack &&  centreBlack && !rightBlack)  error =  0;   // C
        else if (!leftBlack &&  centreBlack &&  rightBlack)  error =  1;   // C R
        else if (!leftBlack && !centreBlack &&  rightBlack)  error =  2;   // R
        else {
          // Line lost: keep pushing the way it was last heading
          if      (lastError > 0) error =  2;
          else if (lastError < 0) error = -2;
          else                    error =  0;
        }
      }

      // ----- PID calculation (one step = one 10 ms loop) -----
      integral += error;
      integral = constrain(integral, -integralLimit / max(Ki, 0.0001), integralLimit / max(Ki, 0.0001));
      if (error == 0) integral = 0;               // anti-windup

      int derivative = error - lastError;
      float steer = Kp * error + Ki * integral + Kd * derivative;
      lastError = error;

      steer = constrain(steer, -1.0, 1.0);   // + = turn right, - = turn left

      // Slow down as the turn gets sharper
      float forward = baseSpeed - (baseSpeed - minSpeed) * fabs(steer);
      int leftSpeed  = (int)(forward + steer * turnGain);
      int rightSpeed = (int)(forward - steer * turnGain);

      setMotor(leftSpeed, rightSpeed);
    }
  }

  // ---------- LCD, 5 times per second ----------
  if (millis() - lastLcdUpdate >= 200) {
    lastLcdUpdate = millis();

    lcd.setCursor(6, 0);
    lcd.print(t, 1);
    lcd.print(finished ? " s End" : " s    ");

    lcd.setCursor(4, 1);
    lcd.print(leftBlack);
    lcd.print(centreBlack);
    lcd.print(rightBlack);
    lcd.print(" e=");
    lcd.print(error);
    lcd.print("  ");
  }
}
