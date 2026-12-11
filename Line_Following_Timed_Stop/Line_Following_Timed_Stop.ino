// ------ Include Library ------ 
#include <LiquidCrystal.h>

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

// ---------- Encoders (analog, polled) ----------
struct Encoder {
  int pin;
  int highThreshold;
  int lowThreshold;
  bool isHigh;
  long count;
};

//                pin  high low  isHigh count
Encoder encL = { A4, 600, 300, false, 0 };   // CHANGE thresholds from Serial test
Encoder encR = { A5, 600, 300, false, 0 };   // CHANGE thresholds from Serial test

#define CIRCUMFERENCE 20.42
const float PULSES_PER_REV = 20.0;

void updateEncoder(Encoder &e) {
  int v = analogRead(e.pin);
  if (!e.isHigh && v > e.highThreshold) {
    e.isHigh = true;
    e.count++;
  }
  else if (e.isHigh && v < e.lowThreshold) {
    e.isHigh = false;
  }
}

// ---------- Driving parameters (tune these) ----------
const int   baseSpeed  = 150;     // speed on straights (raise once it follows well)
const int   minSpeed   = 100;     // forward speed during the sharpest turn
const int   turnGain   = 200;     // how hard the wheels differ at full steer
const float steerStep  = 0.30;    // steering ramp per 10 ms when a sensor sees black
const float steerDecay = 0.97;    // steering fades per 10 ms when both see white
const float minKick    = 0.5;     // minimum steering when a sensor first sees black

// ---------- T-junction (finish) detection ----------
// Steering is NOT checked any more: an angled approach has a large steer value
// when the second sensor reaches the bar, so a steer check would never stop the car.
const unsigned long finishConfirmedTime = 40;    // ms: both sensors must be black this long
const unsigned long finishEnabledTime   = 1000;  // ms: never finish in the first second

float steer = 0;                   // -1 (full left) ... +1 (full right)
unsigned long lastSteerUpdate = 0;
unsigned long lastLcdUpdate = 0;
unsigned long startTime = 0;

bool finished = false;             // true once the T junction is detected
float finishTime = 0;              // frozen run time at the finish
unsigned long bothBlackSince = 0;  // when both sensors first saw black (0 = not now)
bool finishEnabled = false;        // finish detection only active once enabled

int stopsDone = 0;               // NEW: counts how many 2 s stops have been done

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
  pinMode(rightIR, INPUT);

  lcd.begin(16, 2);
  lcd.print("Dist:");
  lcd.setCursor(0, 1);
  lcd.print("Time:");

  startTime = millis();
}

void loop() {
  // Poll encoders every pass so pulses are not missed
  updateEncoder(encL);
  updateEncoder(encR);

  // Time freezes once the finish line is detected
  float t = finished ? finishTime : (millis() - startTime) / 1000.0;

  // ---------- Line following, updated every 10 ms ----------
  if (millis() - lastSteerUpdate >= 10) {
    lastSteerUpdate = millis();

    if (finished) {
      setMotor(0, 0);
    }
    else {
      bool leftBlack  = (digitalRead(leftIR)  == BLACK);
      bool rightBlack = (digitalRead(rightIR) == BLACK);

      // Enable finish detection once the car is on the track and both see white
      if (!leftBlack && !rightBlack && millis() - startTime >= finishEnabledTime) {
        finishEnabled = true;
      }

      if (leftBlack && rightBlack) {
        // Both black: T junction (or a very sharp corner).
        if (bothBlackSince == 0) bothBlackSince = millis();

        if (finishEnabled && millis() - bothBlackSince >= finishConfirmedTime) {
          finished = true;
          finishTime = t;
          setMotor(0, 0);
          return;                            // skip the rest this pass
        }
        // otherwise keep the current steering (sharp corner)
      }
      else {
        bothBlackSince = 0;
        if (leftBlack) {
          steer -= steerStep;
          if (steer > -minKick) steer = -minKick;   // at least a firm left
        }
        else if (rightBlack) {
          steer += steerStep;
          if (steer < minKick) steer = minKick;     // at least a firm right
        }
        else {
          steer *= steerDecay;               // both white: straighten out smoothly
        }
      }

      steer = constrain(steer, -1.0, 1.0);

      // Slow down as the turn gets sharper
      float forward = baseSpeed - (baseSpeed - minSpeed) * fabs(steer);
      int leftSpeed  = (int)(forward + steer * turnGain);
      int rightSpeed = (int)(forward - steer * turnGain);

      setMotor(leftSpeed, rightSpeed);
    }
  }

  // MOVED: distance is calculated here so the stop check below can use it too
  float distance = ((encL.count + encR.count) / 2.0) / PULSES_PER_REV * CIRCUMFERENCE;

  // ---------- LCD, 5 times per second ----------
  if (millis() - lastLcdUpdate >= 200) {
    lastLcdUpdate = millis();

    lcd.setCursor(6, 0);
    lcd.print(distance, 1);
    lcd.print(" cm    ");

    lcd.setCursor(6, 1);
    lcd.print(t, 1);
    lcd.print(finished ? " s End" : " s    ");
  }

  // ---------- 2 s stop at 10 cm (timer paused) ----------
  if (!finished && distance >= 10 && stopsDone < 1) {
    stopsDone++;                         // NEW: so it only stops once
    setMotor(0, 0);

    // NEW: refresh the LCD now so it shows the real stopping distance/time
    lcd.setCursor(6, 0);
    lcd.print(distance, 1);
    lcd.print(" cm    ");
    lcd.setCursor(6, 1);
    lcd.print(t, 1);
    lcd.print(" s    ");

    // NEW: wait 2 s, but keep the timer running on the LCD during the stop
    unsigned long pauseStart = millis();
    while (millis() - pauseStart < 2000) {
      updateEncoder(encL);                 // still count any roll after stopping
      updateEncoder(encR);

      if (millis() - lastLcdUpdate >= 200) {
        lastLcdUpdate = millis();
        lcd.setCursor(6, 1);
        lcd.print((millis() - startTime) / 1000.0, 1);
        lcd.print(" s    ");
      }
    }

    lastSteerUpdate = millis();            // NEW: resume steering cleanly
  }
}