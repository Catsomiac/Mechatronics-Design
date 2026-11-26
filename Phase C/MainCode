#include <Wire.h>
#include <DueFlashStorage.h>
#include "Adafruit_VL53L0X.h"

DueFlashStorage flashStorage;

// ==================================
// ----------- Front Sensor ----------
#define front_address 0x30
#define front_pin 22
Adafruit_VL53L0X fronts = Adafruit_VL53L0X();
VL53L0X_RangingMeasurementData_t measureFront;
// ------------ Left Sensor ----------
#define left_address 0x31
#define left_pin 15
Adafruit_VL53L0X lefts = Adafruit_VL53L0X();
VL53L0X_RangingMeasurementData_t measureLeft;
// ------------ Right Sensor ----------
#define right_address 0x32
#define right_pin 16
Adafruit_VL53L0X rights = Adafruit_VL53L0X();
VL53L0X_RangingMeasurementData_t measureRight;

// --------- Triggers ----------
const float wall = 15.0; // cm

// ---------- MPU-6050 ----------
const int MPU_address = 0x68;
int16_t accelX, accelY, accelZ;
int16_t gyroX, gyroY, gyroZ;
int16_t tempRaw;

const float gyro_scale = 65.5;
const float yaw_sign = 1.0;
float gX_bias = 0, gY_bias = 0, gZ_bias = 0;

// ------------ Turn Setting ----------
const float target_Angle = 90.0;
const float angle_tol = 3.0;
const float break_lead = 9.0; // stop this many degrees early to allow for coasting
const float tilt_limit = 5.0;
const unsigned long settle_ms = 200;
const float yaw_deadBand = 0.2;
const unsigned long pulse_max = 150;
const unsigned long turn_timeOut = 2500;

// ------------ Heading hold (driving straight) ----------
const float heading_tol = 0.5; // degrees of drift allowed before correcting
const float heading_kp = 8.0; // PWM added/removed per degree beyond tolerance
const int max_corr = 60; //max PWM difference between the two sides

float yaw = 0;
bool tiltDetected = false;
unsigned long lastMicros = 0;

// --------- Maze -----------
bool mazeIn = false;
// --------- Motors ---------
const int ENA = 5;
const int ENB = 6;
const int IN1 = 7;
const int IN2 = 8;
const int IN3 = 9;
const int IN4 = 11;

const int avg_speed = 100;
const int turn_speed = 90;
const int corr_speed = 90;

// ---------- Flash log ----------
const uint8_t  log_magic = 0xA5;
const uint32_t log_address  = 4;
const uint8_t  max_logs  = 20;

struct TurnRecord {
  float    angle;
  uint32_t durationMs;
  uint8_t  rightTurn;
  uint8_t  timedOut;
};

struct TurnLog {
  uint8_t    magic;
  uint8_t    count;
  TurnRecord rec[max_logs];
};

TurnLog turnLog;

// ===========================================
// Motor functions
// ===========================================
void forward(int leftSpeed, int rightSpeed){
  analogWrite(ENA, rightSpeed); analogWrite(ENB, leftSpeed);
  digitalWrite(IN1, LOW);   digitalWrite(IN4, LOW); //Counter Clockwise
  digitalWrite(IN2, HIGH);  digitalWrite(IN3, HIGH); // Clockwise
}

void backward(){
  analogWrite(ENA, avg_speed); analogWrite(ENB, avg_speed);
  digitalWrite(IN1, HIGH);   digitalWrite(IN4, HIGH); //Counter Clockwise
  digitalWrite(IN2, LOW);  digitalWrite(IN3, LOW); // Clockwise
}

void spin(bool turnRight, int speed) {
  analogWrite(ENA, speed); analogWrite(ENB, speed);
    if (turnRight) {
          // RIGHT                     LEFT
      digitalWrite(IN1, HIGH);   digitalWrite(IN4, LOW); // Counter Clockwise
      digitalWrite(IN2, LOW);   digitalWrite(IN3, HIGH); // Clockwise
    } else {
      digitalWrite(IN1, LOW);   digitalWrite(IN4, HIGH); // Counter Clockwise
      digitalWrite(IN2, HIGH);   digitalWrite(IN3, LOW); // Clockwise
    }
}

void left() { spin(false, turn_speed); }
void right() { spin(true, turn_speed); }

void stop() {
  analogWrite(ENA, LOW);  analogWrite(ENB, LOW);
}

// =============================================
// MPU Functions
// =============================================
byte initMPU() {
  Wire.beginTransmission(MPU_address);
  Wire.write(0x6B);                        // PWR_MGMT_1: wake up
  Wire.write(0);
  byte err = Wire.endTransmission(true);
  if (err != 0) return err;
  delay(100);

  Wire.beginTransmission(MPU_address);
  Wire.write(0x1A);                        // CONFIG: low-pass filter ~44 Hz (cuts motor vibration)
  Wire.write(0x03);
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU_address);
  Wire.write(0x1B);                        // GYRO_CONFIG: ±500 °/s
  Wire.write(0x08);
  Wire.endTransmission(true);
  delay(100);
  return 0;
}

bool readMPU() {
  Wire.beginTransmission(MPU_address);
  Wire.write(0x3B);                        // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_address, 14, true);

  if (Wire.available() != 14) return false;

  accelX  = Wire.read() << 8; accelX  |= Wire.read();
  accelY  = Wire.read() << 8; accelY  |= Wire.read();
  accelZ  = Wire.read() << 8; accelZ  |= Wire.read();
  tempRaw = Wire.read() << 8; tempRaw |= Wire.read();
  gyroX   = Wire.read() << 8; gyroX   |= Wire.read();
  gyroY   = Wire.read() << 8; gyroY   |= Wire.read();
  gyroZ   = Wire.read() << 8; gyroZ   |= Wire.read();
  return true;
}

void calibrateMPU() {
  Serial.println("Now Calibrating the MPU");
  const int N = 500;
  long gx = 0, gy = 0, gz = 0;
  int samples = 0;


  while (samples < N) {
    if (readMPU()) {
      gx += gyroX; gy += gyroY; gz += gyroZ;
      samples++;
    }
    delay(3);
  }

  gX_bias = gx / (float)N;
  gY_bias = gy / (float)N;
  gZ_bias = gz / (float)N;

}

// Reads the gyro and integrates yaw. Never resets yaw; tilt is only flagged.
bool updateYaw() {
  if (!readMPU()) return false;

  unsigned long now = micros();
  float dt = (now - lastMicros) / 1000000.0;
  lastMicros = now;
  if (dt > 0.1) return true;               // stale gap, skip this sample

  float gx_dps = (gyroX - gX_bias) / gyro_scale;
  float gy_dps = (gyroY - gY_bias) / gyro_scale;
  float gz_dps = (gyroZ - gZ_bias) / gyro_scale;

  if (fabs(gx_dps) > tilt_limit || fabs(gy_dps) > tilt_limit) { 
    tiltDetected = true;
  }
  if (fabs(gz_dps) > yaw_deadBand) {
    yaw += yaw_sign * gz_dps * dt; 
  }
  return true;
}

void settle(unsigned long ms) {
  unsigned long t = millis();
  while (millis() - t < ms) updateYaw();
}
void printSensors() {
  float tempC = (tempRaw / 340.0) + 36.53;
  Serial.print("Accel (X,Y,Z): ");
  Serial.print(accelX); Serial.print(", ");
  Serial.print(accelY); Serial.print(", ");
  Serial.print(accelZ);
  Serial.print(" | Gyro (X,Y,Z): ");
  Serial.print(gyroX); Serial.print(", ");
  Serial.print(gyroY); Serial.print(", ");
  Serial.print(gyroZ);
  Serial.print(" | Temp: ");
  Serial.print(tempC); Serial.println(" C");
}

// =====================================================
// Flash log functions
// =====================================================
void clearLog() {
  memset(&turnLog, 0, sizeof(turnLog));
  turnLog.magic = log_magic;
}

void logTurn(float angle, uint32_t durationMs, bool turnRight, bool timedOut) {
  if (turnLog.count >= max_logs) return;
  TurnRecord &r = turnLog.rec[turnLog.count++];
  r.angle      = angle;
  r.durationMs = durationMs;
  r.rightTurn  = turnRight;
  r.timedOut   = timedOut;
}

void saveLog() {
  if (turnLog.count == 0) {
    Serial.println("Nothing logged this run; keeping previous flash data.");
    return;
  }
  turnLog.magic = log_magic;
  flashStorage.write(log_address, (byte*)&turnLog, sizeof(turnLog));
  Serial.println("Run saved to flash (view it after the next reset).");
}

void printout() {
  TurnLog saved;
  memcpy(&saved, flashStorage.readAddress(log_address), sizeof(saved));

  if (saved.magic != log_magic || saved.count > max_logs) {
    Serial.println("No saved turn data in flash.");
    return;
  }

  Serial.println("===== Saved Turn Log =====");
  float errSum = 0;
  for (uint8_t i = 0; i < saved.count; i++) {
    const TurnRecord &r = saved.rec[i];
    float err = r.angle - target_Angle;
    errSum += fabs(err);

    Serial.print("#");              Serial.print(i + 1);
    Serial.print(" | ");            Serial.print(r.rightTurn ? "Right" : "Left");
    Serial.print(" | Angle: ");     Serial.print(r.angle, 1);
    Serial.print(" deg | Error: "); Serial.print(err, 1);
    Serial.print(" deg | Time: ");  Serial.print(r.durationMs);
    Serial.print(" ms");
    if (r.timedOut) Serial.print(" | TIMED OUT");
    Serial.println();
  }
  if (saved.count > 0) {
    Serial.print("Turns: ");                 Serial.print(saved.count);
    Serial.print(" | Mean absolute error: "); Serial.print(errSum / saved.count, 1);
    Serial.println(" deg");
  }
  Serial.print("Front: "); Serial.println(readFront());
  Serial.println("==========================");
}
// --------- Sensor Reading --------------
float readFront() {
  measureFront.RangeStatus = 4;          // assume failure
  measureFront.RangeMilliMeter = 0;
  fronts.rangingTest(&measureFront, false);
  if (measureFront.RangeStatus == 4) return 999;
  return measureFront.RangeMilliMeter / 10.0;
}
float readRight() {
  rights.rangingTest(&measureFront, false);
  if (measureRight.RangeStatus == 4) return 999;

  return measureRight.RangeMilliMeter / 10.0;
}
float readLeft() {
  fronts.rangingTest(&measureFront, false);
  if (measureFront.RangeStatus == 4) return 999;

  return measureFront.RangeMilliMeter / 10.0;
}

// ------------- Forward driving ------------------
void driveStraight(int baseSpeed, bool keepHeading = false) {
  if(!keepHeading) yaw = 0;
  lastMicros = micros();
  unsigned long lastPrint = 0;
  bool correcting = false;

  while(readFront() > wall) {
    if (!updateYaw()) { Serial.println("MPU read failed"); continue; }
    

    int corr = 0;
    if(fabs(yaw) > heading_tol) {
      float excess = (yaw > 0)? yaw - heading_tol : yaw + heading_tol;
      corr = constrain((int)(heading_kp*excess), -max_corr, max_corr);
    }

    int leftSpeed = constrain(baseSpeed + corr, 0, 255);
    int rightSpeed = constrain(baseSpeed - corr, 0, 255);
    forward(leftSpeed, rightSpeed);

    bool nowCorrecting = (corr !=0);
    if (nowCorrecting != correcting) {
      correcting = nowCorrecting;
      if(correcting) {
        Serial.print("~~ Off course by "); Serial.print(yaw, 1);
        Serial.println(" deg, correcting");
      } else {
        Serial.println("~~ Back on course");
      }
    }
    
  }

}

float turnProgress(bool turnRight) {
  return turnRight ? -yaw : yaw;
}

void turnByGyro(bool turnRight, const char* label) {
  yaw = 0;
  tiltDetected = false;
  lastMicros = micros();
  unsigned long start = millis();
  bool timedOut = false;

  spin(turnRight, turn_speed);
  while (turnProgress(turnRight) < target_Angle - break_lead) {
    if (millis() - start > turn_timeOut) { timedOut = true; break; }
    updateYaw();
  }
  stop();
  settle(settle_ms);

  // Phase 2: small nudges until within tolerance
  int attempts = 0;
  while (!timedOut && attempts < max_corr) {
    float err = target_Angle - turnProgress(turnRight);   // + = undershot, - = overshot
    if (fabs(err) <= angle_tol) break;
    attempts++;

    bool dirRight = (err > 0) ? turnRight : !turnRight;
    spin(dirRight, corr_speed);

    unsigned long pulseStart = millis();
    while (millis() - pulseStart < pulse_max) {
      updateYaw();
      float e = target_Angle - turnProgress(turnRight);
      if (fabs(e) <= angle_tol || e * err < 0) break;  // in tolerance or crossed target
    }
    stop();
    settle(settle_ms);
  }

  uint32_t duration = millis() - start;
  float measured = turnProgress(turnRight);
  bool ok = fabs(measured - target_Angle) <= angle_tol;


  logTurn(measured, duration, turnRight, timedOut);
  yaw = 0;
}

void turnRight() { turnByGyro(true,  "RIGHT"); }
void turnLeft()  { turnByGyro(false, "LEFT");  }

void turnAround() {
  turnByGyro(false, "AROUND (1/2)");
  delay(200);
  turnByGyro(false, "AROUND (2/2)");
}

bool sensorcheck(uint8_t pin, uint8_t address, Adafruit_VL53L0X &tof) {
  digitalWrite(pin, HIGH);
  delay(10);
  bool ok = tof.begin(address);
  Serial.print(ok ? "Sensor OK at 0x" : "Sensor FAILED at 0x");
  Serial.println(address, HEX);
  return ok;
}
void i2cRecover() {
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, OUTPUT);
  for (int i = 0; i < 9; i++) {          // up to 9 clocks frees a stuck device
    digitalWrite(SCL, LOW);  delayMicroseconds(10);
    digitalWrite(SCL, HIGH); delayMicroseconds(10);
  }
  // send a STOP condition
  pinMode(SDA, OUTPUT);
  digitalWrite(SDA, LOW);  delayMicroseconds(10);
  digitalWrite(SCL, HIGH); delayMicroseconds(10);
  digitalWrite(SDA, HIGH); delayMicroseconds(10);
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
}

void setup() {
  pinMode(SDA, INPUT);
  pinMode(SCL, INPUT);
  delay(10);
  Serial.begin(115200);
  if(digitalRead(SDA) == 0 || digitalRead(SCL) == 0) i2cRecover();
  Wire.begin();
  delay(1500);

  // ----- Motor pins ----
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stop();

  // ------ Sensor pins -----
  pinMode(front_pin, OUTPUT); pinMode(left_pin, OUTPUT); pinMode(right_pin, OUTPUT);
  digitalWrite(front_pin, LOW); digitalWrite(left_pin, LOW); digitalWrite(right_pin, LOW);
  delay(10);

  Serial.println("---- PREVIOUS DEMO ----");
  printout();
  clearLog();

  if (!sensorcheck(front_pin, front_address, fronts)) { Serial.print("Can't find"); while(1); }

  if (initMPU() == 0) {
    Serial.println("MPU-6050 connected successfully!");
  } else {
    Serial.println("Connection failed. Check wiring or I2C address (0x68 vs 0x69).");
    while (1);
  }

  calibrateMPU();   // after the filter/range are set
  Serial.println("Done Calibrating");
  lastMicros = micros();
  // sensorcheck(left_pin, left_address, lefts);
  // sensorcheck(right_pin, right_address, rights);
}

void step1() {
  driveStraight(avg_speed);
  unsigned long start = millis();

  while (millis() - start < 3000) {
    if (readMPU()) {
      float tempC = (tempRaw / 340.0) + 36.53;

      Serial.print("Accel (X,Y,Z): ");
      Serial.print(accelX); Serial.print(", ");
      Serial.print(accelY); Serial.print(", ");
      Serial.print(accelZ);

      Serial.print(" | Gyro (X,Y,Z): ");
      Serial.print(gyroX); Serial.print(", ");
      Serial.print(gyroY); Serial.print(", ");
      Serial.print(gyroZ);

      Serial.print(" | Temp: ");
      Serial.print(tempC); Serial.println(" C");
    }
    delay(250);
  }
}

void loop() {
  
}
