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

// -------- Ultrasonic sensor --------
const int trigPin = A4;
const int echoPin = A5;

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

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  lcd.begin(16, 2);
  lcd.clear();
  lcd.print("Start");
  delay(1000);
}

void loop() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin,HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin,LOW);

  long duration = pulseIn(echoPin, HIGH);
  float distance = 0.0343 * duration / 2;

  if (distance <= 25 && distance > 0){
    lcd.clear();
    lcd.print("Rerouting");
    setMotor(-255, -255);
    delay(100);
    setMotor(255 * 0.75, -255 * 0.75);
    delay(600);
  }
  else{
    lcd.clear();
    lcd.print("Moving");
    setMotor(255 * 0.75, 255 * 0.75);
  }
}
