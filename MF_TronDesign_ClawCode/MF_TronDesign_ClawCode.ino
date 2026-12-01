
#include <Servo.h>

Servo myServo;  // create a servo object
            
void setup() {
  myServo.attach(13);   // attaches the servo on pin 9 to the servo object
}

void OpenClaw()
{
  myServo.write(90)
}
void CloseClaw();
{
  myServo.write(180);
}
void loop() {
  OpenClaw();
  delay (500);
  CloseClaw();
  delay (500);
}
