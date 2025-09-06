
#define PORT_B_MSK ((1 << PB0) | (1 << PB1) | (1 << PB2) | (1 << PB3))
#define PIN_8_BIN 0B00000001
#define PIN_9_BIN 0B00000010
#define PIN_10_BIN 0B00000100
#define PIN_11_BIN 0B00001000


void setup() {
  Serial.begin(9600);

  PCICR |= 0b00000001; // Enable Port B for interrupts
  PCMSK0 |= 0b00001111; // Set pin 8 - 11 to trigger interrupts

  DDRB &= ~(PORT_B_MSK); // Set pins to read
}

byte prev_pin8 = 0;
int pin8_start = 0;
int pin8_pulse = 0;

byte prev_pin9 = 0;
int pin9_start = 0;
int pin9_pulse = 0;

byte prev_pin10 = 0;
int pin10_start = 0;
int pin10_pulse = 0;

byte prev_pin11 = 0;
int pin11_start = 0;
int pin11_pulse = 0;

ISR (PCINT0_vect) {
  // Pin 8 Read
  if (prev_pin8 == 0 && (PINB & PIN_8_BIN)) { // Pin 8 RISING
    prev_pin8 = 1;
    pin8_start = micros();
  } else if (prev_pin8 == 1 && !(PINB & PIN_8_BIN)) { // Pin 8 FALLING
    prev_pin8 = 0;
    pin8_pulse = micros() - pin8_start;
  }

  // Pin 9 Read
  if (prev_pin9 == 0 && (PINB & PIN_9_BIN)) { // Pin 9 RISING
    prev_pin9 = 1;
    pin9_start = micros();
  } else if (prev_pin9 == 1 && !(PINB & PIN_9_BIN)) { // Pin 9 FALLING
    prev_pin9 = 0;
    pin9_pulse = micros() - pin9_start;
  }

  // Pin 10 Read
  if (prev_pin10 == 0 && (PINB & PIN_10_BIN)) { // Pin 10 RISING
    prev_pin10 = 1;
    pin10_start = micros();
  } else if (prev_pin10 == 1 && !(PINB & PIN_10_BIN)) { // Pin 10 FALLING
    prev_pin10 = 0;
    pin10_pulse = micros() - pin10_start;
  }

  // Pin 11 Read
  if (prev_pin11 == 0 && (PINB & PIN_11_BIN)) { // Pin 11 RISING
    prev_pin11 = 1;
    pin11_start = micros();
  } else if (prev_pin11 == 1 && !(PINB & PIN_11_BIN)) { // Pin 11 FALLING
    prev_pin11 = 0;
    pin11_pulse = micros() - pin11_start;
  }
}

void loop() {
  Serial.print("Pin 8: "); Serial.print(pin8_pulse);
  Serial.println(" ");

  /*Serial.print("Pin 9: "); Serial.print(pin9_pulse);
  Serial.println(" ");

  Serial.print("Pin 10: "); Serial.print(pin10_pulse);
  Serial.println(" ");

  Serial.print("Pin 11: "); Serial.print(pin11_pulse);
  Serial.println(" ");*/
}
