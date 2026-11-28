#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

RF24 radio(9, 10);  // CE, CSN
const byte address[6] = "00001";

struct Data {
  int16_t throttle;
  int16_t steering;
};

Data data;

// Left motor
const int ENA = 5;
const int IN1 = 7;
const int IN2 = 8;

// Right motor
const int ENB = 6;
const int IN3 = 4;
const int IN4 = 3;

unsigned long lastSignal;

void stopMotors();
void driveMotor(int speed, int enablePin, int pin1, int pin2);

void setup() {
  Serial.begin(9600);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  
  stopMotors();

  radio.begin();
  radio.openReadingPipe(0, address);
  radio.setPALevel(RF24_PA_LOW);
  radio.startListening();

  lastSignal = millis();
}

void loop() {
  if (radio.available()) {
    radio.read(&data, sizeof(data));
    lastSignal = millis();

    int leftMotor = data.throttle + data.steering;
    int rightMotor = data.throttle - data.steering;

    leftMotor = constrain(leftMotor, -255, 255);
    rightMotor = constrain(rightMotor, -255, 255);

    driveMotor(leftMotor, ENA, IN1, IN2);
    driveMotor(rightMotor, ENB, IN3, IN4);
  }

  // Stop if the controller disconnects
  if (millis() - lastSignal > 500) {
    stopMotors();
  }
}

void driveMotor(int speed, int enablePin, int pin1, int pin2) {
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(pin1, HIGH);
    digitalWrite(pin2, LOW);
    analogWrite(enablePin, speed);
  } 
  else if (speed < 0) {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, HIGH);
    analogWrite(enablePin, -speed);
  } 
  else {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
    analogWrite(enablePin, 0);
  }
}

void stopMotors() {
  driveMotor(0, ENA, IN1, IN2);
  driveMotor(0, ENB, IN3, IN4);
}