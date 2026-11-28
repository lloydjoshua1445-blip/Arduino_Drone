#include <Arduino.h>

// 433 MHz receiver
const int RF_RX = 2;

// Motor driver pins
const int ENA = 5;
const int IN1 = 7;
const int IN2 = 8;

const int ENB = 6;
const int IN3 = 4;
const int IN4 = 3;

// Packet configuration
const uint32_t PACKET_MAGIC = 0xA5C39E71;
const unsigned long SIGNAL_TIMEOUT = 500;

struct Data {
    int16_t throttle;
    int16_t steering;
};

Data data = {0, 0};
unsigned long lastSignal = 0;

// Software receiver state
volatile uint32_t receivedBits = 0;
volatile uint8_t bitCount = 0;
volatile bool packetReady = false;
volatile uint32_t packetBits = 0;
volatile unsigned long lastEdge = 0;

void stopMotors() {
    analogWrite(ENA, 0);
    analogWrite(ENB, 0);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
}

void driveMotor(int speed, int en, int a, int b) {
    speed = constrain(speed, -255, 255);

    if (speed > 0) {
        digitalWrite(a, HIGH);
        digitalWrite(b, LOW);
    }
    else if (speed < 0) {
        digitalWrite(a, LOW);
        digitalWrite(b, HIGH);
    }
    else {
        digitalWrite(a, LOW);
        digitalWrite(b, LOW);
    }

    analogWrite(en, abs(speed));
}

// Capture incoming pulse widths
void receiveInterrupt() {
    unsigned long now = micros();
    unsigned long duration = now - lastEdge;
    lastEdge = now;

    // Decode only falling edges
    if (digitalRead(RF_RX) == HIGH) {
        return;
    }

    if (duration > 8000) {
        bitCount = 0;
        receivedBits = 0;
        return;
    }

    if (duration >= 700 && duration <= 1300) {
        receivedBits = (receivedBits << 1);
        bitCount++;
    }
    else if (duration >= 1700 && duration <= 2300) {
        receivedBits = (receivedBits << 1) | 1;
        bitCount++;
    }
    else {
        bitCount = 0;
        receivedBits = 0;
        return;
    }

    if (bitCount == 32) {
        packetBits = receivedBits;
        packetReady = true;
        bitCount = 0;
        receivedBits = 0;
    }
}

void setup() {
    Serial.begin(9600);

    pinMode(RF_RX, INPUT);

    pinMode(ENA, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);

    pinMode(ENB, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    stopMotors();

    attachInterrupt(
        digitalPinToInterrupt(RF_RX),
        receiveInterrupt,
        CHANGE
    );

    lastSignal = millis();

    Serial.println("433 MHz Receiver Ready");
}

void loop() {
    uint32_t packet = 0;
    bool available = false;

    noInterrupts();

    if (packetReady) {
        packet = packetBits;
        packetReady = false;
        available = true;
    }

    interrupts();

    if (available) {
        // Decode a simple 32-bit command:
        // 8-bit marker, 8-bit throttle,
        // 8-bit steering, 8-bit checksum

        uint8_t marker = (packet >> 24) & 0xFF;
        uint8_t throttle = (packet >> 16) & 0xFF;
        uint8_t steering = (packet >> 8) & 0xFF;
        uint8_t checksum = packet & 0xFF;

        if (marker == 0xA5 &&
            checksum == (uint8_t)(marker ^ throttle ^ steering)) {

            data.throttle = ((int)throttle - 127) * 2;
            data.steering = ((int)steering - 127) * 2;

            data.throttle = constrain(data.throttle, -255, 255);
            data.steering = constrain(data.steering, -255, 255);

            lastSignal = millis();

            int leftMotor = constrain(
                data.throttle + data.steering, -255, 255
            );

            int rightMotor = constrain(
                data.throttle - data.steering, -255, 255
            );

            driveMotor(leftMotor, ENA, IN1, IN2);
            driveMotor(rightMotor, ENB, IN3, IN4);

            Serial.print("Throttle: ");
            Serial.print(data.throttle);
            Serial.print(" Steering: ");
            Serial.println(data.steering);
        }
    }

    if (millis() - lastSignal > SIGNAL_TIMEOUT) {
        stopMotors();
    }
}
