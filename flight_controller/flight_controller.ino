/* Madgwick IMU-only example for MPU6050
   - Calibrates gyro biases on startup
   - Reads accel (g) and gyro (deg/s), converts gyro to rad/s
   - Runs MadgwickAHRSupdateIMU() each loop
   - Outputs yaw/pitch/roll in degrees

   IMPORTANT: Set GYRO_SENS and ACCEL_SENS to match your MPU config:
   - Gyro FS: ±250 dps  -> GYRO_SENS = 131.0
              ±500 dps  -> GYRO_SENS = 65.5
              ±1000 dps -> GYRO_SENS = 32.8
              ±2000 dps -> GYRO_SENS = 16.4
   - Accel FS: ±2g  -> ACCEL_SENS = 16384.0
               ±4g  -> ACCEL_SENS = 8192.0
               ±8g  -> ACCEL_SENS = 4096.0
               ±16g -> ACCEL_SENS = 2048.0
*/

#include <Wire.h>
#include "MPU.h"

//MPU myMPU;

// timing
unsigned long lastMicros = 0;

#define PORT_B_MSK ((1 << PB0) | (1 << PB1) | (1 << PB2) | (1 << PB3))
#define PIN_8_BIN 0B00000001
#define PIN_9_BIN 0B00000010
#define PIN_10_BIN 0B00000100
#define PIN_11_BIN 0B00001000

// Roll
byte prev_pin8 = 0;
int pin8_start = 0;
int pin8_pulse = 0;

// Pitch
byte prev_pin9 = 0;
int pin9_start = 0;
int pin9_pulse = 0;

// Throttle
byte prev_pin10 = 0;
int pin10_start = 0;
int pin10_pulse = 0;

// Yaw
byte prev_pin11 = 0;
int pin11_start = 0;
int pin11_pulse = 0;

int int_start = 0;

// ESC Data
int start = 0;
unsigned long zero_timer;

unsigned long timer_ch_1, timer_ch_2, timer_ch_3, timer_ch_4, esc_loop_timer;

ISR (PCINT0_vect) {
  int_start = micros();

  // Pin 8 Read
  if (prev_pin8 == 0 && (PINB & PIN_8_BIN)) { // Pin 8 RISING
    prev_pin8 = 1;
    pin8_start = int_start;
  } else if (prev_pin8 == 1 && !(PINB & PIN_8_BIN)) { // Pin 8 FALLING
    prev_pin8 = 0;
    pin8_pulse = int_start - pin8_start;
  }

  // Pin 9 Read
  if (prev_pin9 == 0 && (PINB & PIN_9_BIN)) { // Pin 9 RISING
    prev_pin9 = 1;
    pin9_start = int_start;
  } else if (prev_pin9 == 1 && !(PINB & PIN_9_BIN)) { // Pin 9 FALLING
    prev_pin9 = 0;
    pin9_pulse = int_start - pin9_start;
  }

  // Pin 10 Read
  if (prev_pin10 == 0 && (PINB & PIN_10_BIN)) { // Pin 10 RISING
    prev_pin10 = 1;
    pin10_start = int_start;
  } else if (prev_pin10 == 1 && !(PINB & PIN_10_BIN)) { // Pin 10 FALLING
    prev_pin10 = 0;
    pin10_pulse = int_start - pin10_start;
  }

  // Pin 11 Read
  if (prev_pin11 == 0 && (PINB & PIN_11_BIN)) { // Pin 11 RISING
    prev_pin11 = 1;
    pin11_start = int_start;
  } else if (prev_pin11 == 1 && !(PINB & PIN_11_BIN)) { // Pin 11 FALLING
    prev_pin11 = 0;
    pin11_pulse = int_start - pin11_start;
  }
}

#include <Servo.h>
Servo esc1, esc2, esc3, esc4;

void setup() {
  Wire.begin();
  Serial.begin(9600);
  delay(100);

  //myMPU.init();
  
  // Interrupt Stuff
  PCICR |= 0b00000001; // Enable Port B for interrupts
  PCMSK0 |= 0b00001111; // Set pin 8 - 11 to trigger interrupts

  DDRB &= ~(PORT_B_MSK); // Set pins to read

  DDRB |= B00110000;
  DDRD |= B11110000;

  while(pin10_pulse < 990 || pin10_pulse > 1020 || pin11_pulse < 1400) {
    start++;

    PORTD |= B11110000;
    delayMicroseconds(1000);
    PORTD &= B00001111;
    delay(3);
    if(start == 125) {
      digitalWrite(12, !digitalRead(12));
      start = 0;
    }
  }


  esc1.attach(4);
  esc2.attach(5);
  esc3.attach(6);
  esc4.attach(7);
  
  esc1.writeMicroseconds(1000);
  esc2.writeMicroseconds(1000);
  esc3.writeMicroseconds(1000);
  esc4.writeMicroseconds(1000);

  delay(5000);

  // ESC Timing
  start = 0;
  zero_timer = micros();

  // DT
  lastMicros = zero_timer;
}

void loop() {
  // Clock Timing
  unsigned long now = micros();
  float dt = (now - lastMicros) / 1000000.0f;
  if (dt <= 0) dt = 0.000001f;
  lastMicros = now;

  /*// ESC Pulse Timing
  while(micros() - zero_timer < 4000);
  zero_timer = micros();

  PORTD |= B11110000;
  timer_ch_1 = pin10_pulse + zero_timer;
  timer_ch_2 = pin10_pulse + zero_timer;
  timer_ch_3 = pin10_pulse + zero_timer;
  timer_ch_4 = pin10_pulse + zero_timer;*/

  esc1.writeMicroseconds(pin10_pulse);
  esc2.writeMicroseconds(pin10_pulse);
  esc3.writeMicroseconds(pin10_pulse);
  esc4.writeMicroseconds(pin10_pulse);
  Serial.println("Writing");

  // Update Sensors/Receivers
  //myMPU.update(dt);

  /*Serial.println(PORTD);
  while(PORTD >= 16) {
    esc_loop_timer = micros();
    if (timer_ch_1 <= esc_loop_timer) PORTD &= B11101111;
    if (timer_ch_2 <= esc_loop_timer) PORTD &= B11011111;
    if (timer_ch_3 <= esc_loop_timer) PORTD &= B10111111;
    if (timer_ch_4 <= esc_loop_timer) PORTD &= B01111111;

  }*/

  /*// Get Euler Rotation
  float yaw, pitch, roll;
  myMPU.getEuler(yaw, roll, pitch);
  Serial.println("Pitch: " + String(pitch) + " " + "Roll: " + String(roll));
  Serial.print("Pin 10: "); Serial.print(pin10_pulse);
  Serial.println(" ");*/

  // Small delay to not spam the bus
  delay(2);
}
