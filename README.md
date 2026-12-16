# TME441-milestone-4
This is the repository for TME 441 Mechatronics milestone 4 

Group: AB

Team: 6

Members: Trevor W, Dante G, Amir M

Description: 

The goal for milestone 4 is to scan a 150 x 150 cm area for blocks with AprilTags. The robot starts at one of the corners. 

Once a block is found, the robot should be able to drive up to the block, pick it up,
bring it to the edge of the bounding area, then drop it flipped 180 degrees. It is expected to complete this process for 2-4 blocks randomly placed throughout the area. 

Once all blocks have been removed the robot needs to return back to its starting corner in its starting position.

Key notes:

When cleaning the pen, the robot must stay within the bounds of the area, though it is allowed to leave slightly when taking a block out.

The robot must also not bump other blocks when navigating the area.

When moving a block out of the area, it should head to the closest boundary to deposit the block.

Limitations:

With our physical grabbing model, it is unable to grab consistently in different block orientations and needs to have proper alignment to successfully pick up the block.

File Descriptions:

camera.ino - 

This is used to use the HuskyLens to detect AprilTags and determine their position relative to the robot. It estimates the distance based on the apparent height and calculates the heading correction needed so that the robot can be aligned with the target.

driving.ino - 

This controls how far the robot travels and rotates. It is done through encoder feedback to measure the movement and calculate the needed motor commands. This also includes ramping of speed so acceleration and deceleration are smoother.

motor_control.h - 

This controls the robot's drive motors using a PID controller and encoder feedback. It calculates the desired speed with the measured speed and actively adjusts the motors' output to reduce the difference. 

navigation.ino - 

This uses the camera to get the measurement of the AprilTag to align and drive towards it. If a tag cannot be found, it will then cause the robot to rotate about itself to search for one. Once found, it will head towards it and stop at a specified distance.

tme441-milestone-3.ino -

This is for the object manipulation, so using a stepper motor, two servo motors, and an ultrasonic sensor. The ultrasonic sensor determines if the block is close enough to be picked up/ the stepper motor is used to then open and close the arms, picking up or dropping the block. Then the servos are used to raise or lower the block. All of them combined allow for the manipulation and removal of a block from a given location.

tme441-milestone4.ino - 

This takes all of the previous systems and uses them to autonomously clear the play pen of tagged blocks. The robot will travel to pre-defined search locations and check for blocks. Once a block is detected, it will make its way over, pick it up, then, determining the closest boundary, make its way over to deposit it outside the play pen. Once at the boundary, it will attempt to flip it 180 degrees with two drops. Once all blocks are removed it will then head back to its starting position.
