/* camera.ino
*  Functions for communicating with the HuskyLens camera
*
*  @author Matthew Ford
*/

// Camera constants
const int frame_center_x = 160;  // HuskyLens screen is 320 px wide
const float deg_per_px = 0.21;  // Measured: degrees turned / pixels the tag moved


// Print a HuskyLens result
void printResult(HUSKYLENSResult result) {
  if (result.command == COMMAND_RETURN_BLOCK) {
    Serial.println(String() + F("Block:xCenter=") + result.xCenter + F(",yCenter=") + result.yCenter + F(",width=") + result.width + F(",height=") + result.height + F(",ID=") + result.ID);
  } else if (result.command == COMMAND_RETURN_ARROW) {
    Serial.println(String() + F("Arrow:xOrigin=") + result.xOrigin + F(",yOrigin=") + result.yOrigin + F(",xTarget=") + result.xTarget + F(",yTarget=") + result.yTarget + F(",ID=") + result.ID);
  } else {
    Serial.println("Object unknown!");
  }
}

/* Estimate range and heading to a tag.
*
*  @param tag_id ID of the desired tag
*  @return TagPose with
*     status  1 = tag found, 0 = tag not in view, -1 = communication error
*     range   [cm] estimated distance to the tag (only if status == 1)
*     heading [deg] positive = tag is left of center (only if status == 1)
*/
TagPose rangeAndHeadingToTag(int tag_id) {
  TagPose pose = {0, 0, 0};

  if (!cam.request(tag_id)) {  // Ask the camera for this tag ID only
    pose.status = -1;
    return pose;
  }

  if (!cam.available()) {
    return pose;  // Tag not in view (status 0)
  }

  HUSKYLENSResult result = cam.read();
  if (result.ID != tag_id || result.height <= 0) {
    return pose;  // invalid tag; treat as not in view
  }

  pose.status = 1;
  pose.range = (3489 / result.height - 3)/2.327;  // Based on experimental data
  pose.heading = lround((frame_center_x - result.xCenter) * deg_per_px);
  return pose;
}

/* Request the latest frame from the HuskyLens and print every detected
*  block/arrow. Prints a message if nothing is seen or communication fails.
*/
void printAllResults() {
  if (!cam.request()) {
    Serial.println(F("Request failed - check wiring / Protocol Type (Serial 9600)"));
    return;
  }
  if (!cam.available()) {
    Serial.println(F("No tags in view"));
    return;
  }
  while (cam.available()) {
    printResult(cam.read());
  }
  Serial.println(F("-----"));  // separates one frame from the next
}
