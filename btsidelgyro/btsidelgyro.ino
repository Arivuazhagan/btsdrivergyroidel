 #define WINDOW_SIZE 3
 #define WINDOW_SIZED 3

// ── Motor pins (global so loop() can see them) ──────────────────────────────
const int rightmotor  = 5;   // BTS RPWM  (forward)
const int rightmotor1 = 9;   // BTS LPWM  (reverse)
const int leftmotor   = 6;   // BTS RPWM  (forward)
const int leftmotor1  = 10;  // BTS LPWM  (reverse)

// ── Motor values (global so loop() can use them) ─────────────────────────────
int rightmotorval  = 0;
int leftmotorval   = 0;
int rightmotorval1 = 0;
int leftmotorval1  = 0;

// ── Moving-average filter for gyro ──────────────────────────────────────────
int INDEX = 0;
float VALUE = 0;
float SUM = 0;
float READINGS[WINDOW_SIZE];
float AVERAGED = 0;
int onval = 0;

// ── Moving-average filter for D-term ────────────────────────────────────────
int INDEXD = 0;
float VALUED = 0;
float SUMD = 0;
float READINGSD[WINDOW_SIZED];
float f_d_term = 0;

// ── PPM receiver ────────────────────────────────────────────────────────────
#define PPM_INPUT_PIN 7
#define PPM_CHANNELS  6
volatile unsigned int ppm[PPM_CHANNELS];
volatile byte currentChannel;

// ── Libraries ───────────────────────────────────────────────────────────────
#include <Servo.h>
#include "Wire.h"
#include "I2Cdev.h"
#include "MPU6050.h"

MPU6050 accelgyro;

// ── IMU raw values ───────────────────────────────────────────────────────────
int16_t ax, ay, az;
int16_t gx, gy, gz;
double gz_scaled = 0;

// ── Yaw / roll PID ──────────────────────────────────────────────────────────
int yaw_rate_max = 600;
float demanded_yaw = 0;
int rollppm  = 1500;
int rollerror = 0;

float roll_kp = 1.0;
float roll_kd = 0.0;
float roll_ki = 0.005;
float i_sum   = 0;
float i_limit = 10;
float p_term  = 0;
float d_term  = 0;

int pitch = 0;

double gyro_z[2]  = {0, 0};
double fgyro_z[2] = {0, 0};

double omega = 2 * 3.14159265 * 0.001;
double prev_time  = 0;
double sampletime = 0;

// ── Stick deadband ───────────────────────────────────────────────────────────
// If BOTH ch1 and ch2 stay within ±STICK_DEADBAND of 1500, stabilization
// is disabled (rollerror = 0).  Increase this value if your TX drifts more.
#define STICK_DEADBAND 50   // 1500 ± 50  →  1450 … 1550

// ────────────────────────────────────────────────────────────────────────────
void setup() {
  Wire.begin();
  Wire.setClock(400000);
  accelgyro.initialize();

  pinMode(rightmotor,  OUTPUT);
  pinMode(rightmotor1, OUTPUT);
  pinMode(leftmotor,   OUTPUT);
  pinMode(leftmotor1,  OUTPUT);

  // Start with motors off
  analogWrite(rightmotor,  0);
  analogWrite(rightmotor1, 0);
  analogWrite(leftmotor,   0);
  analogWrite(leftmotor1,  0);

  pinMode(PPM_INPUT_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(PPM_INPUT_PIN), readPPM, RISING);

  //Serial.begin(115200);

  prev_time = millis();
  delay(5000);
}

// ── Helper: drive one BTS7960 channel ────────────────────────────────────────
//   pwmFwd = RPWM pin,  pwmRev = LPWM pin,  value = -255 … +255
void writeBTS(int pwmFwd, int pwmRev, int value) {
  if (value > 10) {
    analogWrite(pwmRev, 0);
    analogWrite(pwmFwd, value);       // forward
  } else if (value < -10) {
    analogWrite(pwmFwd, 0);
    analogWrite(pwmRev, -value);      // reverse (make positive)
  } else {
    analogWrite(pwmFwd, 0);           // deadband — coast
    analogWrite(pwmRev, 0);
  }
}

// ── Helper: is a PPM channel within deadband of centre? ──────────────────────
bool nearCentre(unsigned int ppmVal) {
  return (ppmVal > (1500 - STICK_DEADBAND)) &&
         (ppmVal < (1500 + STICK_DEADBAND));
}

// ────────────────────────────────────────────────────────────────────────────
void loop() {
  accelgyro.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  sampletime = (millis() - prev_time) / 1000.0;
  prev_time  = millis();

  // ── Kill switch (ch6 < 100) ──────────────────────────────────────────────
  if (ppm[5] < 100) {
    analogWrite(rightmotor,  0);
    analogWrite(rightmotor1, 0);
    analogWrite(leftmotor,   0);
    analogWrite(leftmotor1,  0);
    return;
  }

  // ── Gyro scaling (ch6 armed: 900–1050) ───────────────────────────────────
  if (ppm[5] > 900 && ppm[5] < 1050) {
    if (az > 0)
      gz_scaled = -((double)gz + 240) / 131.0;
    else
      gz_scaled =  ((double)gz + 240) / 131.0;
  }

  if (ppm[5] > 1800) {
    gz_scaled = 0;
  }

  // ── Moving-average on gyro ───────────────────────────────────────────────
  SUM -= READINGS[INDEX];
  VALUE = gz_scaled;
  READINGS[INDEX] = VALUE;
  SUM += VALUE;
  INDEX = (INDEX + 1) % WINDOW_SIZE;
  fgyro_z[0] = SUM / WINDOW_SIZE;

  // ── D-term ───────────────────────────────────────────────────────────────
  d_term = (fgyro_z[0] - fgyro_z[1]) * roll_kd;

  SUMD -= READINGSD[INDEXD];
  VALUED = d_term;
  READINGSD[INDEXD] = VALUED;
  SUMD += VALUED;
  INDEXD = (INDEXD + 1) % WINDOW_SIZED;
  f_d_term = SUMD / WINDOW_SIZED;

  fgyro_z[1] = fgyro_z[0];
  gyro_z[1]  = gyro_z[0];

  // ── Stick deadband check ──────────────────────────────────────────────────
  // Both sticks at neutral → motors off, I-term reset, no stabilization
  bool sticksAtIdle = nearCentre(ppm[0]) && nearCentre(ppm[1]);

  if (sticksAtIdle) {
    // Reset integrator so there's no wind-up while idle
    i_sum = 0;
    rollerror = 0;

    writeBTS(rightmotor, rightmotor1, 0);
    writeBTS(leftmotor,  leftmotor1,  0);
    return;   // nothing more to do this cycle
  }

  // ── PID (only runs when a stick is outside deadband) ─────────────────────
  rollppm = map(ppm[0], 1972, 1032, -yaw_rate_max, yaw_rate_max);
  demanded_yaw = (float)rollppm;
  p_term = (demanded_yaw - fgyro_z[0] - 3) * roll_kp;

  // i_sum += (demanded_yaw - fgyro_z[0] - 3) * roll_ki;  // uncomment if needed
  i_sum = constrain(i_sum, -i_limit, i_limit);

  rollerror = (int)(p_term - f_d_term + i_sum);

  // ── Pitch (throttle) ─────────────────────────────────────────────────────
  pitch = map(ppm[1], 1976, 1020, -500, 500);

  // ── Right motor ──────────────────────────────────────────────────────────
  rightmotorval = constrain(1500 - pitch, 1000, 2000);
  rightmotorval = constrain(rightmotorval + rollerror, 1000, 2000);

  // ── Left motor ───────────────────────────────────────────────────────────
  leftmotorval = constrain(1500 - pitch, 1000, 2000);
  leftmotorval = constrain(leftmotorval - rollerror, 1000, 2000);

  // ── Map to -255 … +255 for BTS7960 ───────────────────────────────────────
  rightmotorval1 = map(rightmotorval, 1000, 2000, -255, 255);
  leftmotorval1  = map(leftmotorval,  1000, 2000, -255, 255);

  // ── Write to BTS7960 drivers ──────────────────────────────────────────────
  writeBTS(rightmotor, rightmotor1, rightmotorval1);
  writeBTS(leftmotor,  leftmotor1,  leftmotorval1);

  /*Serial.print(rightmotorval1);
  Serial.print(',');
  Serial.println(leftmotorval1);*/
  //Serial.println(ppm[5]);
}

// ── PPM ISR ──────────────────────────────────────────────────────────────────
void readPPM() {
  static unsigned int startTime;
  unsigned int pulseWidth = micros() - startTime;
  startTime = micros();

  if (pulseWidth > 3000) {
    currentChannel = 0;
  } else if (currentChannel < PPM_CHANNELS) {
    ppm[currentChannel++] = pulseWidth;
  }
}

// ── Low-pass filter (unused but kept) ────────────────────────────────────────
float lpf(double prev_filtered, double prev_unfiltered,
          double current_val,   double prev_val,
          double T,             double omega_f)
{
  float alpha = (2 - T * omega_f) / (2 + T * omega_f);
  float beta  = T * omega_f / (2 + T * omega_f);
  return alpha * prev_val + beta * (current_val + prev_unfiltered);
}
