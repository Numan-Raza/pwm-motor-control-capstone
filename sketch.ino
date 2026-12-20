// Closed-loop complementary PWM motor controller - Arduino UNO (L&T Capstone PS-3)
// Timer2 phase-correct PWM: OC2A=D11 (PWM_H), OC2B=D3 (PWM_L, inverted) + software dead-time
// A0 = setpoint pot, A1 = position-feedback pot, D2 = emergency-stop (INT0), D9 = servo (actuator monitor)
#include <Servo.h>
const uint8_t PIN_H = 11, PIN_L = 3, PIN_ESTOP = 2, PIN_SERVO = 9;
const uint8_t DEAD_TICKS = 8;       // 8 x 0.5 us = 4 us per edge (Timer2 clk = 16 MHz/8)
const float   KP = 0.8f;
Servo servo;
volatile bool estopTrip = false;
bool outputsOn = false;

void pwmEnable() {
  TCCR2A = _BV(COM2A1) | _BV(COM2B1) | _BV(COM2B0) | _BV(WGM20);  // phase-correct, A non-inv, B inv
  TCCR2B = _BV(CS21);                                             // prescaler 8 -> 3.92 kHz
  outputsOn = true;
}
void pwmDisable() {                 // safe state: both switches OFF
  TCCR2A = 0; TCCR2B = 0;
  digitalWrite(PIN_H, LOW); digitalWrite(PIN_L, LOW);
  outputsOn = false;
}
void estopISR() { pwmDisable(); estopTrip = true; }   // reacts within a few cycles

void setDuty(uint8_t d) {           // complementary pair with dead gap between OCR2A and OCR2B
  uint16_t b = (uint16_t)d + DEAD_TICKS; if (b > 255) b = 255;
  OCR2A = d; OCR2B = (uint8_t)b;
}
void setup() {
  Serial.begin(115200);
  pinMode(PIN_H, OUTPUT); pinMode(PIN_L, OUTPUT);
  pinMode(PIN_ESTOP, INPUT_PULLUP);
  servo.attach(PIN_SERVO);
  attachInterrupt(digitalPinToInterrupt(PIN_ESTOP), estopISR, FALLING);
  setDuty(0); pwmEnable();
  Serial.println(F("Closed-loop PWM motor controller ready"));
}
void loop() {
  if (estopTrip && digitalRead(PIN_ESTOP) == HIGH) {   // released -> resume
    estopTrip = false; setDuty(0); pwmEnable(); Serial.println(F("E-STOP released - resuming"));
  }
  int sp = analogRead(A0), fb = analogRead(A1);         // 0..1023
  int err = sp - fb;
  int duty = constrain(128 + (int)(KP * err / 4.0f), 0, 255 - DEAD_TICKS);   // 128 = 50 % at zero error
  if (!estopTrip) {
    setDuty((uint8_t)duty);
    servo.write(map(duty, 0, 255, 0, 180));
  }
  Serial.print(F("SP=")); Serial.print(sp); Serial.print(F(" FB=")); Serial.print(fb);
  Serial.print(F(" ERR=")); Serial.print(err); Serial.print(F(" DUTY=")); Serial.print(duty);
  Serial.println(estopTrip ? F(" STATE=ESTOP") : F(" STATE=RUN"));
  delay(100);
}
