#include <Arduino.h>

#define SENSOR_PIN_X1 A0
#define SENSOR_PIN_X2 A1
#define SENSOR_PIN_R A2
#define PWM_PIN 6
#define TIME_PIN 7

#define CTRL_CONSTANT_X1D -0.9274 // -1.88f para emular la no realimentación
#define CTRL_CONSTANT_X2D -1.4987 // 0 para emular la no realimentación
#define CTRL_CONSTANT_KPRE 0.9266 // 1.88 para emular la no realimentación
#define DC_OFFSET 2.5

#define PERIODO_INT 10
unsigned long tref = 0;

void setup() {
  pinMode(PWM_PIN, OUTPUT);
  pinMode(TIME_PIN, OUTPUT);
  tref = millis() + PERIODO_INT;
}

void loop() {
  unsigned long t = millis();
  if (t >= tref)
  {
    // Actualizo el nuevo tiempo de interrupción
    tref = t + PERIODO_INT;
    digitalWrite(TIME_PIN, HIGH);

    // Leo los valores de cuenta del conversor
    int digitalValueX1 = analogRead(SENSOR_PIN_X1);
    int digitalValueX2 = analogRead(SENSOR_PIN_X2);
    int digitalValueR = analogRead(SENSOR_PIN_R);

    // Los convierto a valores de tensión (diferencia respecto del nivel de continua establecido)
    float analogVoltageX1 = ((digitalValueX1 * 5.00) / 1023.00) - DC_OFFSET;
    float analogVoltageX2 = ((digitalValueX2 * 5.00) / 1023.00) - DC_OFFSET;
    float analogVoltageR = ((digitalValueR * 5.00) / 1023.00) - DC_OFFSET;

    // Calculo la nueva salida
    float inputAnalogValue = CTRL_CONSTANT_KPRE * analogVoltageR
                             + CTRL_CONSTANT_X1D * analogVoltageX1
                             + CTRL_CONSTANT_X2D * analogVoltageX2
                             + DC_OFFSET;

    // Trunco la salida a valores que estén dentro del rango de [1,5V; 3,5V] para evitar inversión
    // de fase en los operacionales
    if (inputAnalogValue > 3.5f)
      inputAnalogValue = 3.5f;
    if (inputAnalogValue < 1.5f)
      inputAnalogValue = 1.5f;

    // Actualizo las salidas
    analogWrite(PWM_PIN, (int)((inputAnalogValue / 5) * 255));
    digitalWrite(TIME_PIN, LOW);
  }
}
