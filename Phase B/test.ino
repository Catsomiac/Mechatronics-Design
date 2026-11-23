/* Arduino Due: MPU-6050 turning test
   Drives forward, turns by gyro (yaw integration), logs each turn to flash,
   and printout() prints the saved log. */

#include <Wire.h>
#include <DueFlashStorage.h>

DueFlashStorage flashStorage;

// ---------- MPU-6050 ----------
const int MPU_ADDR = 0x68;           // 0x69 if AD0 is HIGH
int16_t accelX, accelY, accelZ;
int16_t gyroX, gyroY, gyroZ;
int16_t tempRaw;

const float GYRO_SCALE  = 131.0;     // LSB per °/s at ±250°/s (default)
const float ACCEL_SCALE = 16384.0;   // LSB per g at ±2g (default)

float gX_bias = 0, gY_bias = 0, gZ_bias = 0;
float aX_bias = 0, aY_bias = 0, aZ_bias = 0;

// ---------- Turn detection ----------
const float TARGET_ANGLE    = 90.0;
const float ANGLE_TOLERANCE = 3.0;
const float TILT_RATE_LIMIT = 10.0;  // °/s allowed on gyro X/Y (pitch/roll)
const float ACCEL_LIMIT_G   = 0.15;  // g allowed on accel X/Y (linear movement)
const float YAW_DEADBAND    = 1.0;   // °/s ignored as noise/drift
const unsigned long TURN_TIMEOUT_MS = 4000;  // give up if a turn never completes
const unsigned long SETTLE_MS       = 250;   // keep measuring after stopping (coasting)

float yaw = 0;
bool pureTurn = false;
unsigned long lastMicros = 0;

// ---------- Motors ----------
const int ENA = 5;
const int ENB = 6;
const int IN1 = 7;
const int IN2 = 8;
const int IN3 = 9;
const int IN4 = 11;

const int AVG_SPEED  = 150;
const int TURN_SPEED = 100;

// ---------- Flash log ----------
const uint8_t  LOG_MAGIC = 0xA5;     // marks flash as holding valid data
const uint32_t LOG_ADDR  = 4;
const uint8_t  MAX_LOGS  = 20;

struct TurnRecord {
  float    angle;        // measured angle in degrees
  uint32_t durationMs;
  uint8_t  rightTurn;    // 1 = right, 0 = left
  uint8_t  timedOut;     // 1 = never reached target
};

struct TurnLog {
  uint8_t    magic;
  uint8_t    count;
  TurnRecord rec[MAX_LOGS];
};

TurnLog turnLog;   // RAM copy for the current run

// =====================================================
// Motor functions
// =====================================================
void forward(int speed) {
  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void backward(int speed) {
  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void right() {
  analogWrite(ENA, TURN_SPEED);
  analogWrite(ENB, TURN_SPEED);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void left() {
  analogWrite(ENA, TURN_SPEED);
  analogWrite(ENB, TURN_SPEED);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void stop() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// =====================================================
// MPU functions
// =====================================================
bool readMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                         // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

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
  const int N = 500;
  long gx = 0, gy = 0, gz = 0, ax = 0, ay = 0, az = 0;
  int samples = 0;

  Serial.println("Calibrating... keep the car still.");

  while (samples < N) {
    if (readMPU()) {
      ax += accelX; ay += accelY; az += accelZ;
      gx += gyroX;  gy += gyroY;  gz += gyroZ;
      samples++;
    }
    delay(3);
  }

  aX_bias = ax / (float)N;
  aY_bias = ay / (float)N;
  aZ_bias = az / (float)N;
  gX_bias = gx / (float)N;
  gY_bias = gy / (float)N;
  gZ_bias = gz / (float)N;

  Serial.println("Calibration done.");
}

// Reads the MPU and updates yaw. Returns false if the read failed.
// requirePure = true: only integrate during a clean flat turn (no tilt/linear motion).
bool updateYaw(bool requirePure = true) {
  if (!readMPU()) return false;

  unsigned long now = micros();
  float dt = (now - lastMicros) / 1000000.0;
  lastMicros = now;

  float gx_dps = (gyroX  - gX_bias) / GYRO_SCALE;
  float gy_dps = (gyroY  - gY_bias) / GYRO_SCALE;
  float gz_dps = (gyroZ  - gZ_bias) / GYRO_SCALE;
  float ax_g   = (accelX - aX_bias) / ACCEL_SCALE;
  float ay_g   = (accelY - aY_bias) / ACCEL_SCALE;

  bool noTilt   = fabs(gx_dps) < TILT_RATE_LIMIT && fabs(gy_dps) < TILT_RATE_LIMIT;
  bool noLinear = fabs(ax_g) < ACCEL_LIMIT_G && fabs(ay_g) < ACCEL_LIMIT_G;
  pureTurn = noTilt && noLinear;

  if (pureTurn || !requirePure) {
    if (fabs(gz_dps) > YAW_DEADBAND) {
      yaw += gz_dps * dt;
    }
  } else {
    yaw = 0;   // not a clean turn, so restart the measurement
  }
  return true;
}

// =====================================================
// Flash log functions
// =====================================================
void clearLog() {
  memset(&turnLog, 0, sizeof(turnLog));
  turnLog.magic = LOG_MAGIC;
}

void logTurn(float angle, uint32_t durationMs, bool turnRight, bool timedOut) {
  if (turnLog.count >= MAX_LOGS) return;
  TurnRecord &r = turnLog.rec[turnLog.count++];
  r.angle      = angle;
  r.durationMs = durationMs;
  r.rightTurn  = turnRight;
  r.timedOut   = timedOut;
}

// Write the RAM log to flash. Call only while stopped (flash writes stall the CPU)
// and sparingly (flash has limited write cycles).
void saveLog() {
  if (turnLog.count == 0) {
    Serial.println("Nothing logged this run; keeping previous flash data.");
    return;
  }
  turnLog.magic = LOG_MAGIC;
  flashStorage.write(LOG_ADDR, (byte*)&turnLog, sizeof(turnLog));
  Serial.println("Run saved to flash (view it after the next reset).");
}

// Print whatever is currently stored in flash
void printout() {
  TurnLog saved;
  memcpy(&saved, flashStorage.readAddress(LOG_ADDR), sizeof(saved));

  if (saved.magic != LOG_MAGIC || saved.count > MAX_LOGS) {
    Serial.println("No saved turn data in flash.");
    return;
  }

  Serial.println("===== Saved Turn Log =====");
  float errSum = 0;
  for (uint8_t i = 0; i < saved.count; i++) {
    const TurnRecord &r = saved.rec[i];
    float err = r.angle - TARGET_ANGLE;
    errSum += fabs(err);

    Serial.print("#");           Serial.print(i + 1);
    Serial.print(" | ");         Serial.print(r.rightTurn ? "Right" : "Left");
    Serial.print(" | Angle: ");  Serial.print(r.angle, 1);
    Serial.print(" deg | Error: "); Serial.print(err, 1);
    Serial.print(" deg | Time: "); Serial.print(r.durationMs);
    Serial.print(" ms");
    if (r.timedOut) Serial.print(" | TIMED OUT");
    Serial.println();
  }
  if (saved.count > 0) {
    Serial.print("Turns: ");               Serial.print(saved.count);
    Serial.print(" | Mean absolute error: "); Serial.print(errSum / saved.count, 1);
    Serial.println(" deg");
  }
  Serial.println("==========================");
}

// =====================================================
// Gyro-controlled turning
// =====================================================
// =====================================================
// Gyro-controlled turning
// =====================================================
void turnByGyro(bool turnRight, const char* label) {
  yaw = 0;
  lastMicros = micros();
  unsigned long start = millis();
  bool timedOut = false;

  Serial.print(">>> TURNING ");
  Serial.println(label);

  if (turnRight) right(); else left();

  while (fabs(yaw) < TARGET_ANGLE) {
    if (millis() - start > TURN_TIMEOUT_MS) { timedOut = true; break; }
    updateYaw();
  }
  stop();
  uint32_t duration = millis() - start;

  // Keep measuring while the car coasts to a halt
  unsigned long settleStart = millis();
  while (millis() - settleStart < SETTLE_MS) updateYaw(false);

  float measured = fabs(yaw);
  bool ok = fabs(measured - TARGET_ANGLE) <= ANGLE_TOLERANCE;

  Serial.print("<<< DONE ");
  Serial.print(label);
  Serial.print(": ");
  Serial.print(measured, 1);
  Serial.print(" deg (");
  Serial.print(timedOut ? "timed out" : (ok ? "within tolerance" : "outside tolerance"));
  Serial.println(")");

  logTurn(measured, duration, turnRight, timedOut);
  yaw = 0;
}

void turnRight() { turnByGyro(true,  "RIGHT"); }
void turnLeft()  { turnByGyro(false, "LEFT");  }

void turnAround() {
  Serial.println("##### TURNING AROUND (180) #####");
  turnByGyro(false, "AROUND (1/2)");
  delay(200);
  turnByGyro(false, "AROUND (2/2)");
  Serial.println("##### AROUND COMPLETE #####");
}

// =====================================================
// Test steps
// =====================================================
// STEP 1: Drive forward for 3 s while printing raw MPU readings
void step1() {
  forward(AVG_SPEED);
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

// STEP 2: Slow down gradually and stop before turning
void step2() {
  int speed = AVG_SPEED;
  while (speed > 0) {
    speed = max(0, speed - 20);
    forward(speed);
    delay(200);
  }
  stop();
}

// STEP 3: Gyro-measured turns
void step3() {
  forward(AVG_SPEED);
  delay(3000);
  stop();
  delay(500);

  turnRight();
  delay(500);
  stop();
  delay(500);
  turnLeft();
  delay(500);
  stop();
  delay(500);
  turnAround();
  delay(500);
}

// =====================================================
// Setup / Loop
// =====================================================
int steps = 1;

void setup() {
  Serial.begin(115200);
  delay(1500);   // give the Serial Monitor time to connect

  // Motor pins first, so the motors are in a known (off) state
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stop();

  // Previous demo's results, still in flash from the last run
  Serial.println("---- PREVIOUS DEMO ----");
  printout();
  Serial.println("---- NEW RUN STARTING ----");

  clearLog();   // clears the RAM copy only; flash is untouched until saveLog()

  // MPU-6050 setup
  Wire.begin();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  byte error = Wire.endTransmission(true);
  delay(100);

  if (error == 0) {
    Serial.println("MPU-6050 connected successfully!");
  } else {
    Serial.println("Connection failed. Check wiring or I2C address (0x68 vs 0x69).");
    while (1);
  }

  calibrateMPU();
  lastMicros = micros();
}

void loop() {
  switch (steps) {
    case 1:
      Serial.println("Step 1");
      for (int i = 1; i < 7; i++) {
        step1();                           // forward 3 s with sensor printout
        stop();
        delay(500);
        if (i % 2 == 0) {
          Serial.println(">>> TURNING RIGHT (timed)");
          right();
        } else {
          Serial.println(">>> TURNING LEFT (timed)");
          left();
        }
        delay(500);
        stop();
        Serial.println("<<< TURN DONE (timed)");
        delay(500);
      }
      steps++;
      break;

    case 2:
      Serial.println("Step 2");
      step2();
      steps++;
      break;

    case 3:
      Serial.println("Step 3");
      step3();
      saveLog();
      steps++;
      break;

    default:
      stop();                              // all tests done
      break;
  }
}