#include <Wire.h>
#include <DueFlashStorage.h>
#include "Adafruit_VL53L0X.h"
#include <Servo.h>

DueFlashStorage flashStorage;

Servo myArm;
Servo myClaw;
int pos = 40;
bool pickup = false;   // false = next deploy drops, true = next deploy picks up

// ----------- Servo settings (TUNE: set to your hardware) ----------
const int arm_pin     = 3;
const int claw_pin    = 4;    // PLACEHOLDER: set to the pin your claw servo is wired to
const int claw_open   = 90;   // PLACEHOLDER: claw open angle
const int claw_closed = 20;   // PLACEHOLDER: claw closed angle
const int arm_up       = 40;  // resting position
const int arm_floor    = 180; // lowest arm position (passes the 3 cm platform height on the way down)

// ------------- Enums (kept at the top so Arduino's auto-prototypes can see them) ----------
enum Trigger {trig_front, trig_right, trig_left};
enum Side {side_right, side_left, side_none};
enum TurnType {turn_right, turn_left, turn_around};

// ==================================
// ----------- Front Sensor ----------
#define front_address 0x30
#define front_pin 22
Adafruit_VL53L0X fronts = Adafruit_VL53L0X();
VL53L0X_RangingMeasurementData_t measureFront;
// ------------ Left Sensor ----------
#define left_address 0x31
#define left_pin 50
Adafruit_VL53L0X lefts = Adafruit_VL53L0X();
VL53L0X_RangingMeasurementData_t measureLeft;
// ------------ Right Sensor ----------
#define right_address 0x32
#define right_pin 33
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
const float yaw_sign = -1.0;
float gX_bias = 0, gY_bias = 0, gZ_bias = 0;

// ------------ Turn Setting ----------
const float target_Angle = 90.0;
const float angle_tol = 2.0;
const float break_lead = 9.0; // stop this many degrees early to allow for coasting
const float tilt_limit = 2.0;
const unsigned long settle_ms = 200;
const float yaw_deadBand = 0.2;
const unsigned long pulse_max = 60; //ms
const unsigned long turn_timeOut = 2500;

// ------------ Heading hold (driving straight) ----------
const float heading_tol = 0.5; // degrees of drift allowed before correcting
const float heading_kp = 8.0; // PWM added/removed per degree beyond tolerance
const int max_corr = 60; //max PWM difference between the two sides

// ------------ Centring between side walls ----------
const float corridor_max = 30.0; // PLACEHOLDER: both sides must read below this (cm) to count as a corridor
const float centre_start = 4.0;  // start correcting when one side is this much closer (cm) AND still closing in
const float centre_stop  = 1.5;  // stop correcting once both sides are within this (cm)
const float centre_kp    = 6.0;  // PWM per cm of offset
const float centre_kd    = 20.0; // PWM per cm of change between readings (damps zig-zagging)

float yaw = 0;
bool tiltDetected = false;
unsigned long lastMicros = 0;

// --------- Maze -----------
bool mazeIn = false;

// Forward path through the maze. The 1st turn_around drops the package, the 2nd picks one up.
//  0  turn_right   right gap: bottom entrance of the maze
//  1  turn_right   skip the 1st right pocket, take the 2nd (drop-off pocket)
//  2  turn_around  front wall: drop the package
//  3  turn_left    drive straight across the entrance corridor (skip that left opening),
//                  turn left into the retrieval pocket
//  4  turn_around  front: pick up the package
const int maze_turns = 5;
TurnType Turn[maze_turns] = {turn_right, turn_right, turn_around, turn_left, turn_around};
int      Skip[maze_turns] = {0,          1,          0,           1,         0};

// Path out of the maze after the pickup
//  0  turn_right  front wall at the top of the retrieval pocket's row
//  1  turn_right  right gap: back down the entrance corridor
//  2  turn_left   front wall outside the maze entrance, then head back toward the ramp
const int return_turns = 3;
TurnType Return[return_turns]      = {turn_right, turn_right, turn_left};
Side     ReturnWatch[return_turns] = {side_none,  side_right, side_none};

// After a side opening is detected, drive this long so the car is centred in the opening before turning
const unsigned long clear_ms = 250; // TUNE on the real maze

// --------- Motors ---------
const int ENA = 5;
const int ENB = 6;
const int IN1 = 7;
const int IN2 = 8;
const int IN3 = 9;
const int IN4 = 11;

const int avg_speed = 150;
const int turn_speed = 200;
const int corr_speed = 160;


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

// Sections
int stages = 0; //Terrain = 0, Ramp = 1, maze = 2, Return = 3
bool turnedAr = false;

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

void pivot(bool turnRight, int speed) {
  analogWrite(ENA, speed); analogWrite(ENB, speed);
    if (turnRight) {
          // RIGHT                     LEFT
      digitalWrite(IN1, LOW);   digitalWrite(IN4, LOW); // Counter Clockwise
      digitalWrite(IN2, LOW);   digitalWrite(IN3, HIGH); // Clockwise
    } else {
      digitalWrite(IN1, LOW);   digitalWrite(IN4, LOW); // Counter Clockwise
      digitalWrite(IN2, HIGH);   digitalWrite(IN3, LOW); // Clockwise
    }
}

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

  updateTerrain(gx_dps, gy_dps);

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
  rights.rangingTest(&measureRight, false);
  if (measureRight.RangeStatus == 4) return 999;

  return measureRight.RangeMilliMeter / 10.0;
}

float readLeft() {
  lefts.rangingTest(&measureLeft, false);
  if (measureLeft.RangeStatus == 4) return 999;

  return measureLeft.RangeMilliMeter / 10.0;
}


// ------------- Forward driving ------------------
Trigger Signals[6];

Trigger opposite (Trigger t) {
  return (t == trig_right) ? trig_left : trig_right;
}


const float gap = wall + 10;
const int open_need = 4;

// Drives straight with gyro heading hold, and re-centres between the side walls when the car is
// angled (one side much closer and still getting closer). Returns what stopped it.
Trigger driveStraight(int baseSpeed, Side watch = side_right, bool keepHeading = false, int skip = 0) {
  if(!keepHeading) yaw = 0;
  lastMicros = micros();
  bool correcting = false;
  bool armed = false;
  int openCount = 0;
  int skipped = 0;   // openings already driven past

  // Side readings: one side is read per loop (alternating) so the loop stays as fast as before
  float rightD = readRight();
  float leftD  = readLeft();
  float prevRight = rightD, prevLeft = leftD;
  float prevDiff = rightD - leftD;
  bool readRightNext = true;

  while(true) {
    if (!updateYaw()) { Serial.println("MPU read failed"); continue; }

    // ---- Read one side this loop ----
    // While an opening still has to be skipped, read the watched side every loop so the thin wall
    // between two openings isn't missed. Otherwise alternate sides.
    bool skipPending = (watch != side_none) && (skipped < skip);
    bool freshRight;
    if (skipPending) { freshRight = (watch == side_right); }
    else             { freshRight = readRightNext; readRightNext = !readRightNext; }
    if (freshRight) { prevRight = rightD; rightD = readRight(); }
    else            { prevLeft  = leftD;  leftD  = readLeft();  }

    // ---- Centring check (only when there's a wall on both sides) ----
    bool corridor = (rightD < corridor_max) && (leftD < corridor_max);
    float diff = rightD - leftD;   // negative = right wall closer, positive = left wall closer

    if (skipPending) {
      if (correcting) { correcting = false; yaw = 0; }   // other side is stale here, so no centring
    } else if (!corridor) {
      if (correcting) { correcting = false; yaw = 0; }   // lost a wall: hold current heading
    } else if (!correcting) {
      bool rightCloser = diff < 0;
      bool closing = rightCloser ? (freshRight && rightD < prevRight)
                                 : (!freshRight && leftD < prevLeft);
      if (fabs(diff) > centre_start && closing) correcting = true;
    } else if (fabs(diff) < centre_stop) {
      correcting = false;
      yaw = 0;            // centred: lock this heading in for the gyro
    }

    // ---- Steering ----
    int corr = 0;
    if (correcting) {
      // Steer away from the closer wall; the gyro is ignored here since its heading is the wrong one
      float c = centre_kp * diff + centre_kd * (diff - prevDiff);
      corr = constrain((int)c, -max_corr, max_corr);
    } else if(fabs(yaw) > heading_tol) {
      float excess = (yaw > 0)? yaw - heading_tol : yaw + heading_tol;
      corr = constrain((int)(heading_kp*excess), -max_corr, max_corr);
    }
    prevDiff = diff;

    int leftSpeed = constrain(baseSpeed + corr, 0, 255);
    int rightSpeed = constrain(baseSpeed - corr, 0, 255);
    forward(leftSpeed, rightSpeed);

    if (readFront() <= wall) {stop(); return trig_front;}

    // ---- Gap detection on the watched side ----
    // Only uses a fresh reading of that side, and is paused while centring (an angled car reads
    // a longer side distance, which looked like a gap before)
    if(watch != side_none && !correcting) {
      bool fresh = (watch == side_right) ? freshRight : !freshRight;
      if (fresh) {
        float r = (watch == side_right) ? rightD : leftD;
        if (r <= gap) { armed = true; openCount = 0; }
        else if (armed && ++openCount >= open_need ) {
          if (skipped < skip) {
            // Not this one: keep driving, and wait to see the wall again before counting the next opening
            skipped++;
            armed = false;
            openCount = 0;
          } else {
            stop();
            return (watch == side_right) ? trig_right : trig_left;
          }
        }
      }
    }
  }
}

// Drives straight (with heading hold) for a set time, so the car moves into a side opening before turning.
// Stops early if a wall shows up in front.
void driveFor(int baseSpeed, unsigned long ms) {
  yaw = 0;
  lastMicros = micros();
  unsigned long start = millis();

  while (millis() - start < ms) {
    if (!updateYaw()) continue;

    int corr = 0;
    if(fabs(yaw) > heading_tol) {
      float excess = (yaw > 0)? yaw - heading_tol : yaw + heading_tol;
      corr = constrain((int)(heading_kp*excess), -max_corr, max_corr);
    }
    forward(constrain(baseSpeed + corr, 0, 255), constrain(baseSpeed - corr, 0, 255));

    if (readFront() <= wall) break;
  }
  stop();
}

float turnProgress(bool turnRight) {
  return turnRight ? -yaw : yaw;
}


void turnByGyro(bool turnRight, const char* label, int degree) {
  yaw = 0;
  tiltDetected = false;
  lastMicros = micros();
  unsigned long start = millis();
  bool timedOut = false;

  if(stages == 2 && !turnedAr) {spin(turnRight, turn_speed); }
  else spin(turnRight, turn_speed);
  while (turnProgress(turnRight) < degree - break_lead) {
    if (millis() - start > turn_timeOut) { timedOut = true; break; }
    updateYaw();
  }
  stop();
  settle(settle_ms);

  // Phase 2: small nudges until within tolerance
  int attempts = 0;
  while (!timedOut && attempts < max_corr) {
    float err = degree - turnProgress(turnRight);   // + = undershot, - = overshot
    if (fabs(err) <= angle_tol) break;
    attempts++;

    bool dirRight = (err > 0) ? turnRight : !turnRight;
    spin(dirRight, corr_speed);

    unsigned long pulseStart = millis();
    while (millis() - pulseStart < pulse_max) {
      updateYaw();
      float e = degree - turnProgress(turnRight);
      if (fabs(e) <= angle_tol || e * err < 0) break;  // in tolerance or crossed target
    }
    stop();
    settle(settle_ms);
  }

  uint32_t duration = millis() - start;
  float measured = turnProgress(turnRight);
  bool ok = fabs(measured - degree) <= angle_tol;


  logTurn(measured, duration, turnRight, timedOut);
  yaw = 0;
}

void turnRight() { turnedAr = false; turnByGyro(true,  "RIGHT", target_Angle); }
void turnLeft()  { turnedAr = false; turnByGyro(false, "LEFT", target_Angle);  }

void turnAround() {
  turnedAr = true;
  turnByGyro(false, "AROUND (1/2)", 180);
}

// Runs one entry from a turn array
void doTurn(TurnType t) {
  switch (t) {
    case turn_right:  turnRight();  break;
    case turn_left:   turnLeft();   break;
    case turn_around: turnAround(); break;
  }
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

  myArm.attach(arm_pin);
  myClaw.attach(claw_pin);
  myArm.write(arm_up);          // arm up (matches deploy's resting position)
  myClaw.write(claw_closed);    // holding the package at the start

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

  if (!sensorcheck(front_pin, front_address, fronts)) { Serial.print("Can't find"); }
  sensorcheck(right_pin, right_address, rights);
  sensorcheck(left_pin, left_address, lefts);   // needed now: the maze watches the left side for turn_left

  if (initMPU() == 0) {
    Serial.println("MPU-6050 connected successfully!");
  } else {
    Serial.println("Connection failed. Check wiring or I2C address (0x68 vs 0x69).");
    while (1);
  }

  calibrateMPU();   // after the filter/range are set
  Serial.println("Done Calibrating");
  lastMicros = micros();
  
}

void deploy() {
  for (pos = arm_up; pos <= arm_floor; pos += 1) {
    myArm.write(pos);
    delay(15);
  }
  delay(300);

  if(pickup) { myClaw.write(claw_closed); } //claw close
  else { myClaw.write(claw_open); }         // claw open
  delay(500);

  for (pos = arm_floor; pos >= arm_up; pos -= 1) {
    myArm.write(pos);
    delay(15);
  }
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

const float terrain_on   = 4.0;     // °/s smoothed: above this = terrain
const float terrain_off  = 2.0;     // °/s smoothed: below this = calm
const unsigned long calm_ms = 1000; // must stay calm this long

float shake = 0;
bool  onTerrain = true;          // fail-safe: assume terrain until proven flat
bool  sawTerrain = false;        // latch: exit only after real terrain was seen
unsigned long calmSince = 0;

void updateTerrain(float gx_dps, float gy_dps) {
  float m = (fabs(gx_dps) + fabs(gy_dps)) * 0.5;
  shake += 0.1 * (m - shake);                       // low-pass

  if (shake > terrain_on) {
    onTerrain = true; sawTerrain = true; calmSince = millis();
  } else if (shake < terrain_off) {
    if (onTerrain && millis() - calmSince > calm_ms) onTerrain = false;
  } else {
    calmSince = millis();                           // in the grey zone, restart the timer
  }
}

void terrainGround() {
  stages = 0;
  while (true) {
    Trigger t = driveStraight(avg_speed);

    if(t == trig_front) {
      delay(150);
      turnRight();
      delay(150);
    }

    if (sawTerrain && !onTerrain) { stages++; break;}
  }
}

// Lower level: drive to the front wall and turn right, twice, then hand over to the maze
int steps = 0;
void lowerLevel() {
  stages = 1;
  while (steps < 3) {
    Trigger t = driveStraight(avg_speed, side_none);   // only the front wall triggers a turn here
    if(t == trig_front) {
      delay(150);
      turnRight();
      delay(150);
      steps++;
    }
  }
  stages++;
}

// Drives until the trigger for this turn, then does it.
// watch = side_none: front wall only. Otherwise: gap on that side (after skipping 'skip' openings),
// with the front wall as a fallback.
void takeTurn(TurnType next, Side watch, int skip) {
  Trigger t = driveStraight(avg_speed, watch, false, skip);
  delay(150);

  if (next == turn_around) {
    deploy();            // 1st time drops (pickup = false), 2nd time picks up (pickup = true)
    pickup = !pickup;
    delay(150);
  } else if (t != trig_front) {
    driveFor(avg_speed, clear_ms);   // side opening seen: move into it before turning
    delay(150);
  }

  doTurn(next);
  delay(150);
}

void maze() {
  stages = 2;

  // ---- Forward path: follow Turn[] ----
  for (int i = 0; i < maze_turns; i++) {
    // Watch the side the next turn goes to; turn-arounds wait for the front wall
    Side watch = (Turn[i] == turn_right) ? side_right :
                 (Turn[i] == turn_left)  ? side_left  : side_none;
    takeTurn(Turn[i], watch, Skip[i]);
  }

  // ---- After the pickup: follow Return[] ----
  for (int i = 0; i < return_turns; i++) {
    takeTurn(Return[i], ReturnWatch[i], 0);
  }

  stop();
  saveLog();
  stages = 3;
}

void returning() {
  stages = 3;
  while (steps > 0) {
    Trigger t = driveStraight(avg_speed, side_none);   // only the front wall triggers a turn here
    if(t == trig_front && steps != 1) {
      delay(150);
      turnLeft();
      delay(150);
      steps--;
    } else if (steps == 1) {
      driveStraight(avg_speed, side_none);
      delay(150);
      backward();
      delay(750);
      stop();
      deploy();
      steps--;
      stages++;
    }
  }
}
void loop() {
  switch(stages) {
    case 0:
      terrainGround();
      break;
    case 1:
      lowerLevel();
      break;
    case 2:
      maze();
      break;
    case 3:
      returning();
      break;
    default:
      stop();
      break;
  }
}