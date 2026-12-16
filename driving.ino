/* Complete and document the function definitions below. */
const float ticks_per_cm = 64.81;
const int full_speed = 1500;
const int low_speed = 300;
const int short_speed = 500;
const int ramp_ticks = 600;
const int short_ramp_ticks = 100;  // Short moves slow down over this many ticks before the target

void driveDistance(int distance_cm) {
  int direction = (distance_cm < 0) ? -1 : 1;
  int speed = direction*1500;
  long dist_ticks = abs(distance_cm) * ticks_per_cm;
  long init_sum = enc_r.read() + enc_l.read();
  long traveled = 0;
  resetPID();
  while (traveled < dist_ticks) {
    traveled = abs(enc_r.read() + enc_l.read() - init_sum) / 2;
    int speed = direction * slewSpeed(traveled, dist_ticks);
    updatePID(speed, speed, true);
  }
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
}

void rotateCCW(int angle_deg) {
  int direction = (angle_deg < 0) ? -1 : 1;
  int speed = direction*1500;
  long turn_ticks = lround(abs(angle_deg) * ticks_per_cm * 56.8875 / 360.0);
  long init_diff = enc_r.read() - enc_l.read();
  long init_l = enc_l.read();
  long init_r = enc_r.read();
  long traveled = 0;
  resetPID();
    while (traveled < turn_ticks) {
      traveled = (abs(enc_l.read() - init_l) + abs(enc_r.read() - init_r)) / 2;
      int speed = direction * slewSpeed(traveled, turn_ticks);
      updatePID(-speed, speed, true);
    }
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
}

int slewSpeed(long traveled, long distance){
  if(distance < 2 * ramp_ticks){
    //Short move: run at short_speed, then slow toward low_speed near the target to reduce overrun
    long speed = low_speed + (long)(short_speed - low_speed) * (distance - traveled) / short_ramp_ticks;
    return constrain(speed, low_speed, short_speed);
  }
  long remaining = distance - traveled;
  if (remaining < 0){
    remaining = 0;        //ensures that tick_from_end does not return negative
  } 
  long tick_from_end = min(traveled, remaining);
  if(tick_from_end>=ramp_ticks){  //go full speed when not slewing
    return full_speed;
  }
  return low_speed + (long)(full_speed - low_speed) * tick_from_end/ramp_ticks;
}