#include <Wire.h>

// Offsets de los acelerómetros y giroscopios
#define AX_OFF 158
#define AY_OFF 9
#define AZ_OFF -91
#define GX_OFF 19
#define GY_OFF -42
#define GZ_OFF -26

// Addresses y registros
#define MPU_ADDR 0x68
#define PWR_MGMT 0x6B
#define ACC 0x1B
#define GYR 0x1C
#define LPDF 0x1A

#define GRAVITY 4096.0
#define RAD_TO_DEG 57.29577951 // 180/pi

long Ts;

int16_t Ax, Ay, Az, Temp, Gx, Gy, Gz; // Datos que se obtienen del MPU6050
float Ax_conv, Ay_conv, Az_conv; // Conversión de los datos del acelerómetro
float Pitch_acc, Roll_acc; // Angulos de Pitch y Roll estimados con el acelerómetro
float Pitch, Roll; // Angulos de Pitch y Roll estimados con el filtro complementario
float alpha = 0.96; // Constante del filtro complementario
double dt = 0.000244140625; // Paso para la integración de Euler
void setup()
{
  Wire.begin();
  init_MPU6050();
  Serial.begin(115200);
}

void loop()
{
  // Leo los datos del MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true); // Pido los 14 registros de los 7 datos (LSB y MSB)

  Ax = Wire.read() << 8 | Wire.read();
  Ay = Wire.read() << 8 | Wire.read();
  Az = Wire.read() << 8 | Wire.read();
  Temp = Wire.read() << 8 | Wire.read();
  Gx = Wire.read() << 8 | Wire.read();
  Gy = Wire.read() << 8 | Wire.read();
  Gz = Wire.read() << 8 | Wire.read();

  // Conversión de los valores leídos por el acelerómetro
  Ax_conv = (float)Ax / GRAVITY;
  Ay_conv = (float)Ay / GRAVITY;
  Az_conv = (float)Az / GRAVITY;

  // Estimación de los ángulos de Pitch y Roll con el acelerómetro
  Pitch_acc = atan((Ay_conv - (float)AY_OFF / GRAVITY) / sqrt(Ax_conv * Ax_conv + Az_conv * Az_conv)) * RAD_TO_DEG;
  Roll_acc = -atan((Ax_conv - (float)AX_OFF / GRAVITY) / sqrt(Ay_conv * Ay_conv + Az_conv * Az_conv)) * RAD_TO_DEG;

  // Estimación de los ángulos de Pitch y Roll mediante filtro complementario
  Pitch = alpha * (((float)(Gx - GX_OFF) * dt) + Pitch) + (1 - alpha) * Pitch_acc;
  Roll = alpha * (((float)(Gy - GY_OFF) * dt) + Roll) + (1 - alpha) * Roll_acc;

  Serial.print("|Pitch_acc="); Serial.print(Pitch_acc);
  Serial.print("|Pitch="); Serial.print(Pitch);
  Serial.print("|Roll_acc="); Serial.print(Roll_acc);
  Serial.print("|Roll="); Serial.println(Roll);

  while (micros() - Ts < 4000);
  Ts = micros();
}

void init_MPU6050()
{
  // Inicialización y reset
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(PWR_MGMT);
  Wire.write(0);
  Wire.endTransmission(true);

  // Clock
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(PWR_MGMT);
  Wire.write(0x03);
  Wire.endTransmission(true);

  // Configuración del giroscopio
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(ACC);
  Wire.write(0x18);
  Wire.endTransmission(true);

  // Configuración del acelerómetro
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(GYR);
  Wire.write(0x10);
  Wire.endTransmission(true);

  // Filtro pasabajos digital
  // BW_acc=260Hz, t_delay_acc=0ms; BW_gyr=256Hz, t_delay_gyr=0.98ms
  // f_s=8kHz
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(LPDF);
  Wire.write(0x00);
  Wire.endTransmission(true);
}
