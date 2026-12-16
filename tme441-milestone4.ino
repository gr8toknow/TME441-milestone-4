/* tme441-milestone4.ino
*  Clear the play pen: find every tagged block, carry it out by the shortest path,
*  flip it upside down, then return to the starting corner and heading.
*
*  Start at the bottom-left corner of the pen, facing "up" along the left edge.
*  Coordinates: +x = right, +y = up, so the start heading is 90 degrees and the
*  pen covers x and y from 0 to pen_cm.
*
*  Position comes from robot_pose (dead reckoning in motor_control.h), which is
*  zero at power-on: don't move the robot by hand after switching it on.
*/

// Tune these on the robot
const int pen_cm = 150;
const int exit_cm = 10;       // drive this far past the boundary before dropping
const int backup_cm = 12;     // back away from a dropped block before lowering the arm
const int flip_carry_cm = 15; // drive forward before the second drop
const int max_creep_cm = 20;  // give up on a grab after creeping this far
const int max_blocks = 12;
const int max_empty_scans = 2; // head home after this many empty scans in a row

// Places to stop and spin while searching (all inside the pen)
const int search_points[][2] = {{0, 0}, {75, 75}, {110, 110}, {40, 110}, {40, 40}, {110, 40}};
const int num_points = sizeof(search_points) / sizeof(search_points[0]);

bool block_done[32] = {false};               // Indexed by tag ID
int blocks_removed = 0;

// Turn, then wait for the camera to get a steady frame
void turn(int deg) {
  rotateCCW(deg);
  delay(settle_time);
}

// Turn the short way to a heading [rad]
void turnTo(float theta) {
  delay(settle_time);  // Let the wheels stop, then count the coasting
  updatePose();
  float diff = theta - robot_pose.theta;
  turn(lround(degrees(atan2(sin(diff), cos(diff)))));
}

void goTo(float x, float y) {
  updatePose();
  float dist = hypot(x - robot_pose.x, y - robot_pose.y);
  if (dist < 3) return;
  turnTo(atan2(y - robot_pose.y, x - robot_pose.x));
  driveDistance(lround(dist));
}

// Tag ID of the closest block in view that hasn't been removed, or 0 if none
int nearestBlock() {
  int best_id = 0;
  int best_height = 0;
  if (!cam.request()) return 0;
  while (cam.available()) {
    HUSKYLENSResult result = cam.read();
    if (result.ID > 0 && result.ID < 32 && !block_done[result.ID] && result.height > best_height) {
      best_id = result.ID;
      best_height = result.height;
    }
  }
  return best_id;
}

// Line up with a block and stop stop_dist short of it
bool approachBlock(int id) {
  for (int tries = 0; tries < 10; tries++) {
    TagPose pose = rangeAndHeadingToTag(id);
    if (pose.status != 1) return false;
    if (abs(pose.heading) > min_correction_deg) {
      turn(pose.heading);
      continue;
    }
    driveDistance(pose.range - stop_dist);
    return true;
  }
  return false;
}

// Arm down and claw open: creep up to the block, close and raise it
bool grabBlock() {
  resetPID();
  float start = robot_pose.s;
  int rangeCm;
  bool found;
  do {
    updatePID(low_speed, low_speed, false);
    rangeCm = rangeToTarget();
    found = rangeCm > 0 && rangeCm <= grab_range_cm;
  } while (!found && robot_pose.s - start < max_creep_cm);
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);

  if (!found) return false;
  stm.step(-800);           // Close the claw
  rotateServoSlow(0, 180);  // Raise
  return true;
}

// Open the claw while raised so the block falls and rolls 90 degrees
void dropBlock() {
  delay(1000);
  stm.step(800);
}

void removeBlock(int id) {
  if (!approachBlock(id)) return;
  if (!grabBlock()) {
    driveDistance(-backup_cm);
    return;
  }
  updatePose();
  float grab_x = robot_pose.x;
  float grab_y = robot_pose.y;

  // Head straight for whichever edge is closest
  float to_edge = grab_x;                                   // left edge, x = 0
  float heading = PI;
  if (pen_cm - grab_x < to_edge) { to_edge = pen_cm - grab_x; heading = 0; }
  if (grab_y < to_edge)          { to_edge = grab_y;          heading = -HALF_PI; }
  if (pen_cm - grab_y < to_edge) { to_edge = pen_cm - grab_y; heading = HALF_PI; }
  turnTo(heading);
  driveDistance(lround(max(to_edge, 0.0f)) + exit_cm);
  dropBlock();              // First 90 degrees

  driveDistance(-backup_cm);
  rotateServoSlow(180, 0);
  if (grabBlock()) {
    driveDistance(flip_carry_cm);
    dropBlock();            // Second 90 degrees: now upside down
  } else {
    Serial.println(F("Second grab missed, block only turned 90 degrees"));
  }
  block_done[id] = true;
  blocks_removed++;

  // Reverse back along the path just driven, so we don't hit other blocks
  updatePose();
  driveDistance(-lround(hypot(robot_pose.x - grab_x, robot_pose.y - grab_y)));
  rotateServoSlow(180, 0);
}

// Spin one full turn looking for a block
int scanForBlock() {
  for (int step = 0; step < 360 / search_deg; step++) {
    int id = nearestBlock();
    if (id != 0) return id;
    turn(search_deg);
  }
  return 0;
}

void milestone4() {
  svm1.attach(41, 500, 2500);
  svm2.attach(39, 500, 2500);
  stm.setSpeed(10);
  writeBothServos(0);  // Arm down
  stm.step(800);       // Claw open
  theta_offset = HALF_PI;        // Robot starts facing up (+y)
  robot_pose.theta = HALF_PI;

  // Cycle through the search points until several scans in a row find nothing
  int empty_scans = 0;
  int point = 0;
  while (empty_scans < max_empty_scans && blocks_removed < max_blocks) {
    goTo(search_points[point][0], search_points[point][1]);
    int id = scanForBlock();
    if (id == 0) {
      empty_scans++;
      point = (point + 1) % num_points;
    } else {
      empty_scans = 0;
      removeBlock(id);
    }
  }

  goTo(0, 0);
  turnTo(HALF_PI);  // Face up again, as at the start
  Serial.println(F("Play pen clear"));
}
