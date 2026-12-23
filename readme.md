# DARM MK2
### Created By: The Matter Forge
#### PROJECT PERIOD: 12/2026 - Present

<img src="photos/showcase.jpg" width="50%">

---
## Kinematics and Robotics Learning Platform

A custom designed 2-DOF planar robotic arm with independent absolute joint angles.

Made from extra 3d-Printer hardware ith the goal of making a custom motion system from the spare motors, belts, and pulleys I had.

I built this robot to test my ability to create a motion system that follows basic kinematic functions like Foward and Inverse Kinematics.
I also wanted a new way to control my robot so i used my RC transmitter as a way to send signal values to the microcontroller.
I wanted to work out a mechanical design that allows for manipulation of 2 links without having to fix the motor to the link.
The intention behind this was to make the arm as lightweight and fast as possible while still being really rigid. 

This is the first version of the robot and its only got 2 links for simplicity.
End-effector development, gripping mechanisms, and object manipulation were intentionally excluded from the initial scope.
I figured it would be a great opportunity to turn into a fun interactive kinematics learning project once it was developed more.

---

## Specifications


### Important characteristics
- Both motors control their respective links independently.
- Both angles are measured relative to the same global horizontal X-axis.
- The second link's orientation is NOT calculated as theta1 + theta2.
- This robot uses independent absolute-angle forward kinematics, unlike traditional articulated robots.

The forward kinematics are:

x1 = L1 * cos(theta1) y1 = L1 * sin(theta1)
x2 = x1 + L2 * cos(theta2) y2 = y1 + L2 * sin(theta2)

### Current Capabilities
- Two independent rotational joints.
- Absolute joint-angle representation.
- Forward kinematics.
- Inverse kinematics.
- Two-dimensional workspace positioning.

### Future Development
- Command over different control schemes (joint angle vs cartesian)
- Trajectory planning
- further comprehension of fundamental principles
- End effector development

---

## Bill of Materials (BOM)

## Electronics
- ELEGOO Mega
- 2 x TMC2209 Stepper Drivers
- R88 Radiomaster Receiver 
- Stepper Motor Wires and Connectors

### Hardware & Fasteners
- 2 x 25mm M3 bolts
- 2 x 16mm M3 Bolts
- 4 x 35mm M3 Bolts
- 4 x 4mm M3 Bolts
- 4 x M3 Hex nuts
- 2 x 50mm M5 Bolts
- 1 x 20mm Bolt
- 6 x M5 hex nuts
- 6 x M5 Hex Washers
- 8 x Wood Screws 3mm Diameter

### Motors & Bearings
- 2 x 42-40 motors
- 2 x 625zz bearings
- 1 x 6705zz bearing and washer

### Pulleys & Belts
- 4 x 20t gt2 shaft pulleys
- 2 x 20t gt2 idlers
- 2 x 188-2GT-6 Timing Belt
- 1 x 2GT-6 custom length Timing Belt
