// Define de PINES a utilizar
#define DIR_PIN_0 8
#define DIR_PIN_1 9
#define PWM_PIN   10
#define LED_PIN   12
#define FTR_PIN   A0

// Se definen las variables globales
typedef long ADC_t;
long Kp = 0;
long Ki = 0;
long Kd = 0;
long r = 0;
long elong = 0;
long epid = 0;
char sentido = 0;

// Funciones
void PIDInit();
void processADCMeasure(ADC_t measure);
void PID_updateError(ADC_t data);
void PID_apply(long epid);

// Set up inicial del programa
void setup() {
  pinMode(PWM_PIN, OUTPUT);
  pinMode(DIR_PIN_0, OUTPUT);
  pinMode(DIR_PIN_1, OUTPUT);
  pinMode(FTR_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(LED_PIN, HIGH);

  PIDInit();
  Serial.begin(115200);
}

// Programa principal
void loop() {
  static unsigned long lastExecution = 0;

  ADC_t adcMeasure = analogRead(FTR_PIN);
  processADCMeasure(adcMeasure);

  if ((millis() - lastExecution > 500)) {
    lastExecution = millis();
    // Descomentar para ver el sentido de dirección
    //Serial.write(sentido + '0');
    //Serial.write('\n');
  }
}

// Init de las constantes para el PID
void PIDInit() {
  r = 220;
  Kp = 5;
  Ki = 0.1;
  Kd = 0.8;

  elong = 0;
}

void processADCMeasure(ADC_t measure) {
  PID_updateError(measure);
}

// Función del PID principal
#define PID_SAT 1000
void PID_updateError(ADC_t data) {
  static long dold;
  long e, ediff;

  e = r - data;
  ediff = ((data - dold) / 2) * Kd;
  elong += (e * Ki) / 1000;
  epid = Kp * e + elong + ediff;

  if (epid > PID_SAT)
    epid = PID_SAT;
  else if (epid < -PID_SAT)
    epid = -PID_SAT;

  dold = data;

  PID_apply(epid);
}

// Actualización de los motores
#define INT_MAX 250
void PID_apply(long epid_new) {
  epid_new = epid_new * INT_MAX / PID_SAT;

  if (epid_new > 0) {
    digitalWrite(DIR_PIN_1, HIGH);
    digitalWrite(DIR_PIN_0, LOW);
    sentido = 0;
  }
  else {
    epid_new = (-1) * epid_new;
    digitalWrite(DIR_PIN_0, HIGH);
    digitalWrite(DIR_PIN_1, LOW);
    sentido = 1;
  }
  analogWrite(PWM_PIN, epid_new);
}
