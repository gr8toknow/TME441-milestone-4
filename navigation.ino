/* navigation.ino
*  Functions for navigating the robot to April tags using the HuskyLens camera
*
*  @author Matthew Ford
*/

// Navigation Constants
const int min_correction_deg = 2; // tolerance of center
const int stop_dist = 10; // distance in cm robot should stop from tag
const unsigned long timeout_ms = 20000; // give up if out of view for 20s
const int search_deg = 20;  // turn per search step
const int settle_time = 130; // wait after searching or centering to get new reading


/* Find and approach the specified April tag
*
*  @param tag_id ID number of the desired tag
*  @return 
*     1 = Success
*    -1 = Searched unsuccessfully for a tag for 20 sec
*    -2 = Other error, or lost connection with HuskyLens
*/
int driveToTag(int tag_id) {
  unsigned long start_time = millis();
  
  while(true){
    TagPose pose = rangeAndHeadingToTag(tag_id);

    if (pose.status == -1){ // HuskyLENS error
      return -2;
    }
    if (pose.status == 0) {  // Search for tag
      if (millis() - start_time > timeout_ms) {
        return -1;
      }
      rotateCCW(search_deg);
      delay(settle_time);
      continue;
    }
    start_time = millis();  // Tag seen: restart the search timer

    if (abs(pose.heading) > min_correction_deg) {  // Not lined up: turn toward the tag
      rotateCCW(pose.heading);
      delay(settle_time);
      continue;
    }
    
    driveDistance(pose.range - stop_dist); //drive straight to tag after lines up
    return 1;
  }
}
