/* TME 441
*  Milestone 3 - Object manipulation
*
*  This template includes example code to test your stepper and servo motors.
*  Once you are done testing, you should create your own Arduino sketch and
*  import the rest of your reusable code (motor_control.h and other *.ino files).
*
*  @author Matthew Ford
*  @version 2026
*/
#include <Stepper.h>
#include <Servo.h>

// Global variables for the stepper motor homing function (see below)
volatile bool swPressed = false;  // Flag to indicate if the limit switch is pressed

// Initialize stepper motor with 2048 steps per revolution
// Replace In1, In2, In3, In4 with the pin numbers connected to the stepper motor driver
Stepper stm(2048, 51, 47, 49, 45);

// Initialize servo motors (one Servo object per pin)
Servo svm1;  // pin 41
Servo svm2;  // pin 39

// Set true if the servos are mounted mirrored (facing each other), so svm2
// receives 180 - angle and both turn the lift the same way.
const bool SVM2_MIRRORED = false;
// Per-servo trim in degrees, to even out small mounting differences.
const int SVM1_OFFSET = 0;
const int SVM2_OFFSET = 0;

// Tag 11 grab sequence settings
const int tag11_id = 5;
const int grab_range_cm = 3.5;     // ultrasonic distance that triggers the grab
const int carry_dist_cm = 25;    // distance to drive while holding the object

// Command both servos to the same angle at the same time.
void writeBothServos(int angle) {
  int a2 = SVM2_MIRRORED ? 180 - angle : angle;
  svm1.write(constrain(angle + SVM1_OFFSET, 0, 180));
  svm2.write(constrain(a2 + SVM2_OFFSET, 0, 180));
}

void milestone3Main() {  // renamed: tme441-milestone-2.ino owns main()
  init();

  // Initialize communication interfaces
  Serial.begin(9600);  // USB serial for debugging

  /* Initialize the servo motor
  Replace PIN with the pin number connected to the servo motor control signal.
  The second and third parameters specify the minimum and maximum pulse widths
  corresponding to 0 and 180 degrees. If your servo motor does not turn far
  enough, try adjusting these values.
   */
  svm1.attach(41, 500, 2500);
  svm2.attach(39, 500, 2500);

  // Testing functions. Uncomment the one you want to test.
  //testStepperMotor();
  //rotateServoSlow();
  //testServoMotor();
  //testRangeSensor();
  performRangeTriggeredSequence(3);
}

/*******************************************************************************
 * Testing functions
 *******************************************************************************/
// Slowly rotate the servo motor from 0 - 180 degrees.
void rotateServoSlow(int startAngle, int endAngle){
  int increment = (startAngle <= endAngle) ? 1 : -1;
  for (int angle = startAngle; angle != endAngle + increment; angle += increment) {
    writeBothServos(angle);
    delay(20);
  }
}

// Slowly rotate the servo motor from 0 - 180 degrees.
void rotateServoSlowish(int startAngle, int endAngle){
  int increment = (startAngle <= endAngle) ? 3 : -3;
  for (int angle = startAngle; angle != endAngle + increment; angle += increment) {
    writeBothServos(angle);
    delay(20);
  }
}

// Test the stepper motor by rotating it 1 revolution clockwise and counterclockwise
void testStepperMotor() {
  stm.setSpeed(10);  // Set speed to 10 RPM
  while (true) {
    stm.step(-800); // Rotate 2056 1 revolution counterclockwise
    delay(1000);     // Wait for 1 second

  }
}

// Test the servo motor by moving it between 0 and 180 degrees
void testServoMotor() {
  while (true) {

    writeBothServos(0);    // Move servo to 0 degrees
    delay(500);     // Wait for servo to finish moving
    writeBothServos(30);  // Move servo to 180 degrees
    delay(500);
    writeBothServos(60);    // Move servo to 0 degrees
    delay(500);     // Wait for servo to finish moving
    writeBothServos(90);  // Move servo to 180 degrees
    delay(500);
    writeBothServos(120);  // Move servo to 180 degrees
    delay(500);
    writeBothServos(150);  // Move servo to 180 degrees
    delay(500);
    writeBothServos(180);  // Move servo to 180 degrees
    delay(500);
  }
}

// Get range to target with ultrasonic sensor and print to serial monitor
void testRangeSensor() {
  while (true) {
    int range = rangeToTarget();
    Serial.print("Range to target: ");
    Serial.print(range);
    Serial.println(" cm");
    delay(1000);
  }
}

/*******************************************************************************
 * Helper functions
 *******************************************************************************/

// Wait for an object within maxDistanceCm, then close, lift and hold, lower,
// and reopen the mechanism. Adjust the step counts and servo angles as needed.
void performRangeTriggeredSequence(int maxDistanceCm) {
  int rangeCm;
  do {
    rangeCm = rangeToTarget();
    delay(50);
  } while (rangeCm <= 0 || rangeCm > maxDistanceCm);

  stm.setSpeed(10);
  stm.step(800);       // Ensure the stepper mechanism is open
  writeBothServos(0);        // Ensure the servo is at 0 degrees
  delay(500);          // Allow the servo to reach 0 before closing
  stm.step(-800);      // Close the stepper mechanism
  rotateServoSlow(0, 180);  // Slowly raise the servo
  delay(1000);        // Hold the raised position
  rotateServoSlow(180, 0);  // Slowly lower the servo
  stm.step(800);     // Open the stepper mechanism
}

// Find tag 11, drive up to it, pick it up and raise it.
void tag11Sequence() {
  svm1.attach(41, 500, 2500);
  svm2.attach(39, 500, 2500);

  // Search with small turns and drive up to the tag (stops stop_dist cm short)
  while (driveToTag(tag11_id) != 1) {
    Serial.println(F("Tag 11 not reached, retrying"));
  }

  // Creep forward slowly until the ultrasonic sensor sees the object close enough
  resetPID();
  int rangeCm;
  do {
    updatePID(low_speed, low_speed, false);
    rangeCm = rangeToTarget();
  } while (rangeCm <= 0 || rangeCm > grab_range_cm);
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);

  stm.setSpeed(10);
  stm.step(800);            // Ensure the stepper mechanism is open
  writeBothServos(0);       // Ensure the servo is at 0 degrees
  delay(500);               // Allow the servo to reach 0 before closing
  stm.step(-800);           // Close the stepper mechanism
  rotateServoSlow(0, 180);  // raise the servo
  driveDistance(carry_dist_cm);  // Carry the object forward
  delay(1000);              // Hold the raised position
  stm.step(800);            // Open the stepper mechanism
}

/**
 * Home a stepper motor by rotating until the limit switch is triggered,
 * then backing off slightly to release the switch and establish a known start position.
 * 
 * @param s1 The stepper motor object to home
 * @param SWITCH_PIN The pin number connected to the limit switch
 */
void findStepperHome(Stepper s1, int SWITCH_PIN) {

  s1.setSpeed(10);  // Set speed to 10 RPM

  // Initialize the limit switch
  pinMode(SWITCH_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SWITCH_PIN), toggleSwitch, FALLING);

  while (!swPressed) {
    s1.step(5);  // Rotate by a small increment
  }

  s1.step(-10);  // Reverse a small amount to unpress the switch

  // Detach the interrupt to prevent further triggering
  detachInterrupt(digitalPinToInterrupt(SWITCH_PIN));
}

// Interrupt to toggle limit switch
void toggleSwitch() {
  swPressed = true;
}

/**
 * Measure range to target with ultrasonic sensor
 * @return Range to target in centimeters
 */
int rangeToTarget() {
  const int TRIG = 22;  // Pin connected to the ultrasonic sensor TRIG
  const int ECHO = 23;  // Pin connected to the ultrasonic sensor ECHO

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  // Send trigger pulse
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(15);
  digitalWrite(TRIG, LOW);

  // Measure echo pulse
  long dt = pulseIn(ECHO, HIGH);
  return dt / 58;  // Estimate range to target
}