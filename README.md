# Mechatronics Design
METE 4100U, to design and build an autonomous robot that can drive itself through three different phases, being able to pick up and drop off packages with no human interference.
## Repository structure
| Folder / File | Content |
| --- | --- |
| `Phase A/` | `Phase_A.ino` |
| `Phase B/` | `test.ino `, and `Phase_B.ino` |
| `Phase C/` | `terrainRecords.ino`, `MainCode` |
| `main/Contribution.md `| The members' contributions across all Phases. |
| `main/Electrical_Component.md` |The [electrical components](./Electrical_Components.md) used across the different Phases |


## PHASE A
Phase A covered the basics of driving over multiple terrain types, starting at an initial point with the package in hand (claw). The objective was for the robot to autonomously move from the far right corner at the back and make its way to the front base pad at the left side within a time limit of 120s. 

`Phase A folder` holds the documentation posted

**Programming**

The program runs on an Arduino, specifically the Arduino Due. The file can be found at `./Phase A/Phase_A.ino` as a C++ file. 

The robot utilizes a two-wheel drive, with each side having two wheels connected in parallel on the L298N motor driver. See [Electrical Component](./Electrical_Components.md) for the Components used. This allows the left and right motors to move clockwise or counter-clockwise for forward and backward motion. With two ways to also turn left and right either pivoting on one side of the wheel or letting the center be the center of rotation. 

```
#define ENA 5, ENB 6;
#define IN1 7, IN2 8, IN3 9, IN4 11;
 ...
void forward(bool debug, int16_t in_carSpeed) {
   analogWrite(ENA, in_carSpeed);
   analogWrite(ENB, in_carSpeed);
   // Counter-Clockwise                    Clockwise
   digitalWrite(IN1, LOW);         digitalWrite(IN2, HIGH); // Right Wheels
   digitalWrite(IN3, LOW);         digitalWrite(IN4, HIGH); //Left Wheels
}
void backward(bool debug, int16_t in_carSpeed) { ... }
void left(bool debug, int16_t in_carSpeed) {...}
void right(bool debug, int16_t in_carSpeed) {...}
void stop(){
    analogWrite(ENA, LOW);
    analogWrite(ENB, LOW);
}
```
Where ENA (Enable A) turns the right motors on/off, while ENB (Enable B) does the same for the left side. IN1, IN2, IN3, IN4 indicate the direction at which the motor is spinning. 

The optimum goal is for the car to turn around 90 degrees using a time-based turn as seen in the code below.
```
left();
delay(5000); // ms
```

The package starts with the robot, and therefore we needed a claw or a delivery device of some kind. Initially, we decided on a two-hand claw  which would be at the top of the robot, but due to the unfinished work and the inefficiency of the rod, only one claw hand was used. We utilized the remaining space at the top of the robot to instead go for a push tactic. The hand was then connected to a servo pointing upward, so it could move on the x and y plane to push the payload of the top of the robot. Within the code, this is achieved by including the `<Servo.h>` module, setting the starting phase to be at the angle of 180 degrees. 
```
#include <Servo.h>

void claw(){
  myServo.write(90);
  delay(1000); 1 s
}

void start() { // Called in setup()
  myServo.write(180);
  delay(1000);
  ...
}

void setup() {
  ...
  myServo.attach(3);  // Servo signal wire on D3
  ...
  start();
}
```

**Results**

Despite our best efforts, phase A was incomplete due to one big issue. 
- Wheels
  - During the testing of the robot, we had used the DC motors from an Elegoo kit but had gotten rid of the gears, which was a mistake due to the low torque it provided without them. When we designed our own torque system, it took many different tests, which wore out the friction between the gears and the rod. While the motor is moving alongside some of the gears, due to the lack of tight friction, the rods are not moving either, causing the wheels not to move.
 
## Phase B
Unlike Phase B, which occurred on a multitude of rough terrains, Phase B was tasked with moving down a smooth ramp to a lower level, and then entering and navigating through a maze to retrieve a package before exiting to deliver the package to the upper floor. This changes our design to include three sensors rather than one and to change the wheels to be able to have grip needed as it goes down the slope.  

`Phase B folder` holds all documentation posted
