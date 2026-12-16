/* TME 441
*  Milestone 2 Solution
*
*  Navigate to a series of waypoints using camera input.
*
*  This library does not include driving and motor control functions. You must
*  copy in your own driving.ino and motor_control.h files.
*
*  @author Matthew Ford
*/
#include <Encoder.h>
#include "motor_control.h"
#include "HUSKYLENS.h"
#include <Stepper.h>
#include <Servo.h>

/* A struct is a C++ data type that groups related variables together.
*  Here, TagPose represents the status, range, and heading of a detected tag.
*  You may delete this comment and replace it with your own.
*/
struct TagPose {
  int status;   // 1 if tag is found, 0 if not found, -1 if error
  int range;    // [cm] Range to tag
  int heading;  // [deg] Heading to tag relative to camera
};

HUSKYLENS cam;


int main() {
  init();

  // Initialize communication interfaces
  Serial.begin(9600);
  Serial3.begin(9600);  // HuskyLens

  initMotors();

  // Configure HuskyLens camera
  while (!cam.begin(Serial3)) {
    Serial.println(F("Begin failed!"));
    Serial.println(F("1.Please recheck the \"Protocol Type\" in HUSKYLENS (General Settings>>Protocol Type>>Serial 9600)"));
    Serial.println(F("2.Please recheck the connection."));
    delay(100);
  }

  Serial.println("HuskyLens Connected!");

  // Set the HuskyLens to tag recognition mode
  cam.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
  delay(1000);

  // Grab and carry the object at tag 11 (see tme441-milestone-3.ino)
  tag11Sequence();
  while (true) {}  // Done; skip the waypoint loop below


  // Navigate to each April tag in sequence
  int current_tag = 1;
  while (true) {
    delay(1000);

    Serial.print("Navigating to tag: ");
    Serial.println(current_tag);

    int result = driveToTag(current_tag);

    if (result == 1) {
      Serial.println("Arrived at tag.");
      current_tag = (current_tag < 3) ? current_tag+1 : 1;
    } else if (result == -1) {
      Serial.println(F("Search timed out, trying again"));
    } else {
      Serial.println(F("Lost HuskyLens, reconnecting"));
  }
}
}
