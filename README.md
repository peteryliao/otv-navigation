# OTV Arena Navigation

Arduino code for our ENES100 Over Terrain Vehicle (OTV) at the University of Maryland, Spring 2026. Our mission was the material one: find a cube at the mission site and figure out what it's made of. After that, the OTV has to get past a row of obstacles and drive under the limbo bar to the finish. Position and heading come from the ENES100 overhead camera, which tracks an ArUco marker on top of the robot and sends x, y and theta back over WiFi.

## How it works

- **Mission:** at startup the robot reads its y position, turns toward the mission site and drives there. It then turns in small steps until the ultrasonic sensor sees the cube within 15 cm. A close reading is reported as plastic and anything else as foam, then it backs away. We tested this 40 times and it got 38 right (95%).
- **Obstacles:** it drives forward in short bursts and checks the front ultrasonic sensor. If something is within 15 cm, it marks which of the three lanes is blocked based on its y position, backs up, turns 90°, moves over to an open lane and turns back to face forward. Every 20 loops it re-straightens its heading.
- **Turning:** `turnTo()` turns in small steps and re-reads the heading from the vision system until it's within 0.15 rad of the target.
- **Motor trim:** one motor was faster than the other, so the second motor runs at 83% PWM to keep it driving straight.
- **Limbo:** once it's past x = 2.3 m, it lines up at y = 1.6 m and drives under the limbo bar to the finish.

## Hardware

- Arduino Uno
- 2 DC drive motors on a dual H-bridge driver
- HC-SR04 ultrasonic sensor (front)
- ENES100 WiFi module for the vision system
- INA219 current sensor, linear actuator and servo claw (for the weight part of the mission, which didn't make it into the final code)

## My part

We were an 8-person team. I co-wrote the software with one other teammate: the navigation, obstacle avoidance and path planning, plus the foam vs. plastic classification.

## What I learned

- How to control DC motors with an H-bridge and PWM.
- How to use camera position feedback to steer a robot in a closed loop.
- How ultrasonic sensors measure distance, and how to use one to tell foam from plastic.
- How to structure robot behavior as a state machine.

## Known issues / what I'd improve

This is the code as it ran on the robot. Things I'd fix:

- Between 15 and 20 cm from an obstacle, the robot neither drives nor avoids.
- `moveToLimbo()` heads the wrong way when y is between 1.0 and 1.6.
- A missed ultrasonic echo reads as 0 cm and counts as an obstacle.
- The weight-sensing and claw code never made it into the final run.
