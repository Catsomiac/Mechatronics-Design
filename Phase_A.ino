#include <Servo.h>
#include <Wire.h>
#include "Adafruit_VL53L0X.h"


Servo myServo;

int count = 0;

#define SENSOR1_ADDRESS 0x30

#define Xshut_pin1 14

Adafruit_VL53L0X tof1 = Adafruit_VL53L0X(); //Time of flight

VL53L0X_RangingMeasurementData_t measure1;

/*Arduino pin is connected to the Motor drive module*/
#define ENA 5
#define ENB 6
#define IN1 7
#define IN2 8
#define IN3 9
#define IN4 11

static boolean done = false;

#define carSpeed 250 //PWM(Motor speed/Speed)

unsigned long LT_PreMillis;

enum FUNCTIONMODE
{
  IDLE,               /*free*/
} func_mode = IDLE;    /*Functional mode*/

enum MOTIONMODE {
  LEFT,    /*left*/
  RIGHT,   /*right*/
  FORWARD, /*forward*/
  BACK,    /*back*/
  STOP,    /*stop*/
} mov_mode = STOP; /*move mode*/

/*
  Control motor：Car movement forward
*/
void forward(bool debug, int16_t in_carSpeed) {
  analogWrite(ENA, in_carSpeed);
  analogWrite(ENB, in_carSpeed);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3,LOW);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN4, HIGH);
}
/*
  Control motor：Car moving backwards
*/
void back(bool debug, int16_t in_carSpeed)
{
  analogWrite(ENA, in_carSpeed);
  analogWrite(ENB, in_carSpeed);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}
/*
  Control motor：The car turns left and moves forward
*/
void left(bool debug, int16_t in_carSpeed) {
  analogWrite(ENA, in_carSpeed);
  analogWrite(ENB, in_carSpeed);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}
/*
  Control motor：The car turns right and moves forward
*/
void right(bool debug, int16_t in_carSpeed) {
  analogWrite(ENA, in_carSpeed);
  analogWrite(ENB, in_carSpeed);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);

  digitalWrite(IN4, LOW);
}

/*
  Stop motor control：Turn off the motor drive
*/
void stop(bool debug = false)
{
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);
}


void setup(void)
{
  Serial.begin(115200);
  pinMode(Xshut_pin1, OUTPUT);
  myServo.attach(3);  // Servo signal wire on D3

  //Force Both sensors into shutdown
  digitalWrite(Xshut_pin1, LOW);

  digitalWrite(Xshut_pin1, HIGH);
  delay(10);
  
  if (!tof1.begin(SENSOR1_ADDRESS)) {
    Serial.println("Failed to find ToF1 sensor!");
    while (1);
  }

  pinMode(IN1, OUTPUT); //Motor-driven port configuration
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  start();


}

int sensorcheck() {
  tof1.rangingTest(&measure1, false);

  if (measure1.RangeStatus == 4) {
    return 999;   // out of range / no object seen
  }

  return measure1.RangeMilliMeter / 10;  // cm, integer
}

static boolean goal(){
 if(count >= 2){
  return true;
 }

return false;
}
void claw(){
  myServo.write(90);
  delay(1000);
}
void start(){
  // Move to 90°]
  myServo.write(180);
  delay(1000);

  left(false, 250);

  delay(5000);

  stop(false);
}
void loop()
{
  forward(false, 250);
  
  
  if(sensorcheck() <= 10){
    count++;
    stop(false);
    delay(2000);
    if(count < 2) {
      right(false, 250);
      delay(5000);
    }
    stop(false);
  }

  if(goal()){
    done = true;
    back(false, 250);
    delay(200);
    stop(false);
    claw();
    
  }
  delay(1000);
  if(done){
    stop(false);
    return;
  }
}
