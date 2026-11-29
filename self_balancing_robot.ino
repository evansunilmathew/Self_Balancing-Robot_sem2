#include <Wire.h>

// MPU6050 I2C address
const uint8_t MPU_ADDR = 0x68;

// Motor A (Left) pins
const int ENA = 5;
const int IN1 = 7;
const int IN2 = 8;

// Motor B (Right) pins
const int ENB = 6;
const int IN3 = 9;
const int IN4 = 10;

// PID tuning constants (start conservative and tune on your hardware)
float Kp = 28.0;
float Ki = 0.0;
float Kd = 1.4;

// Target upright pitch angle in degrees (adjust if chassis center of gravity is off)
float setpointAngle = 0.0;

// Filter and PID state
float pitchAngle = 0.0;
float gyroBiasY = 0.0;
float integralError = 0.0;
float prevError = 0.0;
unsigned long lastMicros = 0;

// Deadzone & safety cutoff
const int MIN_MOTOR_PWM = 45;     // Overcomes static friction in gear motors
const int MAX_MOTOR_PWM = 255;
const float MAX_TILT_CUTOFF = 40.0; // Cut motors if robot falls past 40 deg

void writeMPU(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

void initMPU() {
  Wire.begin();
  Wire.setClock(400000); // Fast I2C for responsive control loop

  // Wake up MPU6050
  writeMPU(0x6B, 0x00);
  // Gyro +/- 250 deg/s (FS_SEL = 0 -> 131 LSB/(deg/s))
  writeMPU(0x1B, 0x00);
  // Accel +/- 2g (AFS_SEL = 0 -> 16384 LSB/g)
  writeMPU(0x1C, 0x00);
  // Low-pass filter ~44 Hz (DLPF_CFG = 3) to reduce vibration noise
  writeMPU(0x1A, 0x03);
}

void readRawMPU(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)14, true);

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Skip temperature
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
}

void calibrateGyro(int samples = 500) {
  long sumGy = 0;
  int16_t ax, ay, az, gx, gy, gz;
  for (int i = 0; i < samples; i++) {
    readRawMPU(ax, ay, az, gx, gy, gz);
    sumGy += gy;
    delay(3);
  }
  gyroBiasY = (float)sumGy / samples;
}

void setSingleMotor(int pwmPin, int inA, int inB, int speedVal) {
  if (abs(speedVal) < 5) {
    analogWrite(pwmPin, 0);
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
    return;
  }

  int mag = constrain(abs(speedVal), MIN_MOTOR_PWM, MAX_MOTOR_PWM);
  if (speedVal > 0) {
    // Forward (swap IN1/IN2 or IN3/IN4 if a motor spins backward)
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
  } else {
    // Backward
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
  }
  analogWrite(pwmPin, mag);
}

void driveMotors(int output) {
  if (abs(pitchAngle - setpointAngle) > MAX_TILT_CUTOFF) {
    setSingleMotor(ENA, IN1, IN2, 0);
    setSingleMotor(ENB, IN3, IN4, 0);
    integralError = 0.0;
    return;
  }

  int cmd = constrain(output, -MAX_MOTOR_PWM, MAX_MOTOR_PWM);
  setSingleMotor(ENA, IN1, IN2, cmd);
  setSingleMotor(ENB, IN3, IN4, cmd);
}

void setup() {
  Serial.begin(115200);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  driveMotors(0);

  initMPU();
  delay(200);

  // Hold the robot steady upright during calibration
  calibrateGyro(500);

  // Initialize pitch from accelerometer at rest
  int16_t ax, ay, az, gx, gy, gz;
  readRawMPU(ax, ay, az, gx, gy, gz);
  float accelPitch = atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 180.0 / PI;
  pitchAngle = accelPitch;

  lastMicros = micros();
}

void loop() {
  unsigned long now = micros();
  float dt = (now - lastMicros) / 1000000.0;
  if (dt <= 0.0 || dt > 0.05) {
    lastMicros = now;
    return;
  }
  lastMicros = now;

  int16_t ax, ay, az, gx, gy, gz;
  readRawMPU(ax, ay, az, gx, gy, gz);

  // Convert gyro Y to deg/s and accelerometer to pitch angle (deg)
  float gyroRateY = ((float)gy - gyroBiasY) / 131.0;
  float accelPitch = atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 180.0 / PI;

  // Complementary filter: trusts gyro short-term, accel long-term
  const float alpha = 0.98;
  pitchAngle = alpha * (pitchAngle + gyroRateY * dt) + (1.0 - alpha) * accelPitch;

  // PID calculation
  float error = setpointAngle - pitchAngle;
  integralError = constrain(integralError + error * dt, -50.0, 50.0);
  float derivative = (error - prevError) / dt;
  prevError = error;

  float pidOut = Kp * error + Ki * integralError + Kd * derivative;
  driveMotors((int)pidOut);
}