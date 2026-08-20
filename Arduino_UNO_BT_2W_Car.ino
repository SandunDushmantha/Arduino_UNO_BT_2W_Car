/*
  Bluetooth RC + Obstacle Avoiding Robot Car (Final v8)
  ------------------------------------------------------
  HC-05:  TXD->pin11, RXD->pin12
  Motors: IN1->5, IN2->4, IN3->7, IN4->6, ENA->5V, ENB->5V
  Sensor: TRIG->9, ECHO->8
  Servo:  Signal->3
  LEDs:   A0=Front1, A1=Front2, A3=Back, A4=Left blink, A5=Right blink

  App Buttons:
    Left side ▲ = Forward (F)
    Left side ▼ = Backward (B)
    Right side ◄ = Turn Left (L)
    Right side ► = Turn Right (R)
    Center D-pad = diagonal moves
    Front car icon = Front lights W/w
    Back car icon  = Back light U/u
    Extra X/x = Auto obstacle avoid ON/OFF
*/

#include <Servo.h>
#include <SoftwareSerial.h>

SoftwareSerial BT(11, 12);

#define IN1  5
#define IN2  4
#define IN3  7
#define IN4  6

#define TRIG_PIN  9
#define ECHO_PIN  8
#define SERVO_PIN 3

#define LED_FRONT_1  A0
#define LED_FRONT_2  A1
#define LED_BACK     A3
#define LED_LEFT     A4
#define LED_RIGHT    A5

const bool REVERSE_LEFT  = false;
const bool REVERSE_RIGHT = false;
const int  STOP_DISTANCE  = 15;
const int  TURN_TIME      = 400;
const int  BLINK_INTERVAL = 300;

Servo scanServo;
bool autoMode   = false;
bool leftBlink  = false;
bool rightBlink = false;
unsigned long lastBlinkTime = 0;
bool blinkState = false;

void setup() {
  BT.begin(9600);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(LED_FRONT_1, OUTPUT); pinMode(LED_FRONT_2, OUTPUT);
  pinMode(LED_BACK, OUTPUT);
  pinMode(LED_LEFT, OUTPUT); pinMode(LED_RIGHT, OUTPUT);
  scanServo.attach(SERVO_PIN);
  scanServo.write(90);
  delay(300);
  stopMotors();
  allLightsOff();
}

void loop() {
  if (BT.available() > 0) {
    char cmd = BT.read();
    handleCommand(cmd);
  }
  if (autoMode) obstacleAvoid();
  handleBlink();
}

void handleCommand(char cmd) {
  switch (cmd) {
    case 'F':
      autoMode=false; moveForward();
      leftBlink=false; rightBlink=false; break;

    case 'B':
      autoMode=false; moveBackward();
      leftBlink=false; rightBlink=false; break;

    case 'L':  // Right side ◄ = Turn Left
      autoMode=false; turnLeft();
      leftBlink=true; rightBlink=false; break;

    case 'R':  // Right side ► = Turn Right
      autoMode=false; turnRight();
      rightBlink=true; leftBlink=false; break;

    case 'G':  // Forward-Left diagonal
      autoMode=false;
      digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW);
      digitalWrite(IN3, REVERSE_RIGHT ? LOW : HIGH);
      digitalWrite(IN4, REVERSE_RIGHT ? HIGH : LOW);
      leftBlink=true; rightBlink=false; break;

    case 'I':  // Forward-Right diagonal
      autoMode=false;
      digitalWrite(IN1, REVERSE_LEFT ? LOW : HIGH);
      digitalWrite(IN2, REVERSE_LEFT ? HIGH : LOW);
      digitalWrite(IN3, LOW);  digitalWrite(IN4, LOW);
      rightBlink=true; leftBlink=false; break;

    case 'H':  // Back-Left diagonal
      autoMode=false;
      digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW);
      digitalWrite(IN3, REVERSE_RIGHT ? HIGH : LOW);
      digitalWrite(IN4, REVERSE_RIGHT ? LOW : HIGH);
      leftBlink=true; rightBlink=false; break;

    case 'J':  // Back-Right diagonal
      autoMode=false;
      digitalWrite(IN1, REVERSE_LEFT ? HIGH : LOW);
      digitalWrite(IN2, REVERSE_LEFT ? LOW : HIGH);
      digitalWrite(IN3, LOW);  digitalWrite(IN4, LOW);
      rightBlink=true; leftBlink=false; break;

    case 'S': case 'D':
      autoMode=false; stopMotors();
      leftBlink=false; rightBlink=false; break;

    case 'X': autoMode=true; break;
    case 'x':
      autoMode=false; stopMotors();
      scanServo.write(90);
      leftBlink=false; rightBlink=false; break;

    case 'W':
      digitalWrite(LED_FRONT_1, HIGH);
      digitalWrite(LED_FRONT_2, HIGH); break;
    case 'w':
      digitalWrite(LED_FRONT_1, LOW);
      digitalWrite(LED_FRONT_2, LOW); break;

    case 'U': digitalWrite(LED_BACK, HIGH); break;
    case 'u': digitalWrite(LED_BACK, LOW);  break;
  }
}

void handleBlink() {
  unsigned long now = millis();
  if (now - lastBlinkTime >= BLINK_INTERVAL) {
    lastBlinkTime = now;
    blinkState = !blinkState;
    if (leftBlink) {
      digitalWrite(LED_LEFT,  blinkState ? HIGH : LOW);
      digitalWrite(LED_RIGHT, LOW);
    } else if (rightBlink) {
      digitalWrite(LED_RIGHT, blinkState ? HIGH : LOW);
      digitalWrite(LED_LEFT,  LOW);
    } else {
      digitalWrite(LED_LEFT, LOW);
      digitalWrite(LED_RIGHT, LOW);
    }
  }
}

void allLightsOff() {
  digitalWrite(LED_FRONT_1, LOW); digitalWrite(LED_FRONT_2, LOW);
  digitalWrite(LED_BACK, LOW);
  digitalWrite(LED_LEFT, LOW);    digitalWrite(LED_RIGHT, LOW);
}

void obstacleAvoid() {
  scanServo.write(90); delay(120);
  int front = getDistance();
  if (front == 0 || front > STOP_DISTANCE) {
    moveForward();
  } else {
    stopMotors(); delay(100);
    moveBackward(); delay(250);
    stopMotors(); delay(100);
    int leftD  = sweepMeasure(150);
    int rightD = sweepMeasure(30);
    scanServo.write(90); delay(150);
    if (leftD  == 0) leftD  = 500;
    if (rightD == 0) rightD = 500;
    if (leftD >= rightD) turnLeft();
    else                 turnRight();
    delay(TURN_TIME);
    stopMotors();
  }
}

int sweepMeasure(int angle) {
  scanServo.write(angle); delay(350);
  return getDistance();
}

int getDistance() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long dur = pulseIn(ECHO_PIN, HIGH, 30000);
  if (dur == 0) return 0;
  return dur * 0.034 / 2;
}

void moveForward() {
  digitalWrite(IN1, REVERSE_LEFT  ? LOW : HIGH);
  digitalWrite(IN2, REVERSE_LEFT  ? HIGH : LOW);
  digitalWrite(IN3, REVERSE_RIGHT ? LOW : HIGH);
  digitalWrite(IN4, REVERSE_RIGHT ? HIGH : LOW);
}

void moveBackward() {
  digitalWrite(IN1, REVERSE_LEFT  ? HIGH : LOW);
  digitalWrite(IN2, REVERSE_LEFT  ? LOW : HIGH);
  digitalWrite(IN3, REVERSE_RIGHT ? HIGH : LOW);
  digitalWrite(IN4, REVERSE_RIGHT ? LOW : HIGH);
}

void turnLeft() {
  // Left wheel backward, Right wheel forward
  digitalWrite(IN1, REVERSE_LEFT  ? HIGH : LOW);
  digitalWrite(IN2, REVERSE_LEFT  ? LOW : HIGH);
  digitalWrite(IN3, REVERSE_RIGHT ? LOW : HIGH);
  digitalWrite(IN4, REVERSE_RIGHT ? HIGH : LOW);
}

void turnRight() {
  // Left wheel forward, Right wheel backward
  digitalWrite(IN1, REVERSE_LEFT  ? LOW : HIGH);
  digitalWrite(IN2, REVERSE_LEFT  ? HIGH : LOW);
  digitalWrite(IN3, REVERSE_RIGHT ? HIGH : LOW);
  digitalWrite(IN4, REVERSE_RIGHT ? LOW : HIGH);
}

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}
