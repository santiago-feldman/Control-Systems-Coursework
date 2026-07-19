#include <Arduino.h>

/* Timer 1 setup for Sample */
#include "TimerOne.h"

#define ADC_RES 1023
#define Ki 0
#define Kpote 0.01
#define Ktaco (-0.01)
#define Kp 80
#define Kpre 0
#define RESET_AW 0.85

const unsigned long interval = 10000; // intervalo en us

/* Motor Setup */
const int enA = 6;
const int in1 = 8;
const int in2 = 7;

/* Filter Setup */
const int r_pin = A0;
const int x1_pin = A1;
const int x2_pin = A2;

int r_int = 0;
int x1_int = 0;
int x2_int = 0;
int u = 0;
float integral = 0.0;

/* Prototipos */
float signo(float x);
float f_map(float x, float x_min, float x_max, float y_min, float y_max);
void set_motor_vel(int v);

/*****SETUP*****/
void setup()
{
  Serial.begin(115200);
  Serial.println("Serial Open");

  // Motor Setup
  pinMode(enA, OUTPUT);
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);

  Timer1.initialize(interval); // conversion a us
  Timer1.attachInterrupt(timerCallback);

  delay(1000);
}

/*****LOOP*****/
void loop()
{
}

/* Timer1 Setup Funcions */
void timerCallback()
{
  // Leo los valores
  r_int = analogRead(r_pin);
  x1_int = analogRead(x1_pin);
  x2_int = analogRead(x2_pin);

  float r_volt, x1_volt, x2_volt, u_volt;

  // Conversion de [0,1023] a [-2.5,2.5] V
  r_volt = f_map(float( r_int), 0.0, 1023.0, -2.5, 2.5);
  x1_volt = f_map(float(x1_int), 0.0, 1023.0, -2.5, 2.5);
  x2_volt = f_map(float(x2_int), 0.0, 1023.0, -2.5, 2.5);

  // Control integral
  integral += (r_volt-x1_volt);
  integral = signo(integral)*min(abs(integral),RESET_AW); // Saturacion de la integral

  // Calculo el seiguiente valor de salida
  u_volt = Kp*(r_volt-x1_volt) + Ki*integral-K1*x1_volt-K2*x2_volt+Kpre*r_volt;
  u_volt = signo(u_volt)*min(abs(u_volt), 5.0); // Saturacion de u

  // DAC
  u = int( f_map(u_volt, -5.0, 5.0, -255, 255));
  Serial.print(u);
  set_motor_vel(u);

  // Debug
  //Serial.println("r_: \tx1: \tx2: \tu: ");
  //Serial.println(String(r_volt)+"\t"+ String(x1_volt)+"\t"+ String(x2_volt)+"\t"+ String(u));
}

//Funcion para actualizar las salidas al motor
void set_motor_vel(int v)
{
  //Primero se actualiza el sentido de giro
  if (v == 0)
  {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
  else if (v < 0)
  {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  }
  else
  {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  }

  //Luego se actualiza el valor de PWM
  analogWrite(enA, abs(v));
}

//Funcion que obtiene el signo de un valor x
float signo(float x)
{
  return (x==0 ? 0 : x/abs(x));
}

//Funcion que mapea un valor x, de un marco X a un Y
float f_map(float x, float x_min, float x_max, float y_min, float y_max)
{
  return (x-x_min)*(y_max-y_min)/(x_max-x_min)+y_min;
}
