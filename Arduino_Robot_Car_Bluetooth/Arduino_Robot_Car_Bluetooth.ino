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

int speed = 180;
char lastCmd = 'S';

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

void showStatus() {
  lcd.setCursor(0, 0);
  lcd.print("Cmd: ");
  lcd.print(lastCmd);
  lcd.print("          ");
  lcd.setCursor(0, 1);
  lcd.print("Speed: ");
  lcd.print(speed * 100 / 255);
  lcd.print("%    ");
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  setMotor(0, 0);

  Serial.begin(9600);

  lcd.begin(16, 2);
  lcd.print("Bluetooth car");
  lcd.setCursor(0, 1);
  lcd.print("Waiting...");
}

void loop() {
  if (!Serial.available()) return;

  char c = Serial.read();
  if (c == '\r' || c == '\n') return;     // ignore line endings from terminal apps

  int slow = speed / 3;                   // inner wheel speed on gentle turns

  switch (c) {
    case 'F': case 'f': setMotor( speed,  speed); break;   // forward
    case 'B': case 'b': setMotor(-speed, -speed); break;   // back
    case 'L': case 'l': setMotor( speed, -speed); break;   // spin left
    case 'R': case 'r': setMotor(-speed,  speed); break;   // spin right
    case 'G': case 'g': setMotor( speed,  slow ); break;   // forward-left
    case 'I': case 'i': setMotor( slow ,  speed); break;   // forward-right    
    case 'H': case 'h': setMotor(-speed, -slow ); break;   // back-left
    case 'J': case 'j': setMotor(-slow , -speed); break;   // back-right
    case 'S': case 's': setMotor(0, 0);           break;

    case 'q': speed = 255; break;
    default:
      if (c >= '0' && c <= '9') {
        speed = (c - '0') * 255 / 10;      // '0'..'9' -> 0..229
      }
      else {
        return;                            // unknown character, ignore
      }
  }

  if (!(c >= '0' && c <= '9') && c != 'q') lastCmd = c;
  Serial.print("OK ");                     // reply shows up in terminal apps
  Serial.println(c);
  showStatus();
}
