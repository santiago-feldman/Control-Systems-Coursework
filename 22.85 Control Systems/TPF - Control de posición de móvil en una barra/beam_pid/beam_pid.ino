#include <Servo.h>
#include <Arduino.h>

#define Umax 180 //maximum angle of the servomotr in degrees
#define Umin 0 // minimun angle
#define T 0.09 // sampling time

#define SETPOINT (0.3f)
#define STOP_ERROR (0.02f)
#define ECHO_PIN 3
#define TRIG_PIN 2
#define SERVO_PIN 7
#define POT_PIN A0

Servo servo;

double setpoint, setpoint_prec;
double y, y_prec;
double error;
double P, I, D, U;
boolean Saturation = false;

double Kp = -7.5f;
double Ki = -0.05f;
double Kd = -7.0f;

static unsigned long loop_time = 10000;

// Funciones
float measure_1(void);
float USonicKalmanFilter(float meas);
float getSetPoint();

void setup()
{
  Serial.begin(115200);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(POT_PIN, INPUT);
  servo.attach(SERVO_PIN);

  delay(1000);
  servo.write(90);
  delay(2000);
  setpoint = getSetPoint(); // setpoint
  delay(1000);
  y_prec = measure_1(); // cart
  delay(1000);
}

void loop()
{
  static unsigned long currentT = 0;
  static unsigned long previousT = 0;
  currentT = micros(); // Get current time in microseconds

  if (currentT - previousT > loop_time)
  {
    y = USonicKalmanFilter(measure_1()); // distance of the cart from the sensor ( meters )
    Serial.print(">distance:");
    Serial.println(y, 4);

    error = y - setpoint; // meters

    P = Kp * error;

    I += Ki * error;
    I = constrain(I, -0.5f, 0.5f); // Applies saturation to the integration
    D = (Kd) * (y - y_prec);

    U = P + I + D; //U in radians

    U = round(U * 180 / M_PI); // TransformU in degrees. Now I have : -90°<U<90°

    if ((abs(error) > STOP_ERROR) || U < -8 || U > 8)
    { //-7 y 5
      servo.write(U + 90);
    }
    else
    {
      I = 0;
      servo.write(90);
    }

    y_prec = y;
    setpoint = getSetPoint();
    Serial.print(">setpoint:");
    Serial.println(setpoint, 4);
    previousT = currentT;
  }
}

// Raw measure of ultrasonic distance sensor
float measure_1(void)
{
  long durata = 0;
  float distanza = 0;

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  durata = pulseIn(ECHO_PIN, HIGH);
  distanza = (float)durata / 58.2;

  delay(30);

  if (distanza > 38)
    distanza = 38;
  else if (distanza < 4)
    distanza = 4;

  return 0.01 * distanza; // meters
}

// Applies kalman filter to the ultrasonic distance sensor measure (HC-SR04)
float USonicKalmanFilter(float meas)
{
  static float kdist = 0;
  static float P = 4;
  static float kgain = 0;

  kdist = kdist;
  P = P + 0.00005f;
  kgain = P / (P + 0.000292f);
  kdist = kdist + kgain * (meas - kdist);
  P = (1 - kgain) * P;

  return kdist;
}

// Returns setpoint defined by potentiometer
float getSetPoint()
{
  return (float)map(analogRead(POT_PIN) / 20, 0, 1024 / 20, 100, 350) / 1000.0f;
}
