/* driving.ino
*  driveDistance()   - drive straight forward or backward a set distance
*  backAwayAndOpen() - back up while opening the gripper
*  turnToHeading()   - turn in place to face a heading in the play pen
*/

/**
 * Drive straight a set distance, measured with the wheel encoders.
 * If one wheel gets ahead, it is slowed and the other sped up (K_SYNC),
 * so the robot keeps a straight line.
 * @param cm  distance [cm]; + = forward, - = backward
 */
void driveDistance(float cm) {
  long target_ticks = (long)(fabs(cm) * TICKS_PER_CM);
  long sign = (cm > 0) ? 1 : -1;   // +1 = forward, -1 = backward

  resetPID();
  long start_l = enc_l.read();
  long start_r = enc_r.read();

  while (true) {
    // Distance each wheel has turned so far [ticks]
    long moved_l = abs(enc_l.read() - start_l);
    long moved_r = abs(enc_r.read() - start_r);
    if ((moved_l + moved_r) / 2 >= target_ticks) break;

    // Left ahead -> sync > 0 -> slow left, speed up right (and the reverse)
    long sync = (long)(K_SYNC * (moved_l - moved_r));
    updatePID(sign * (CARRY_SPEED - sync), sign * (CARRY_SPEED + sync));
  }
  stopMotors();
}


/**
 * Drive straight backward a set distance while opening the gripper,
 * so the jaws slide off the cube as the robot pulls away.
 * @param cm  distance to back up [cm], positive number
 */
void backAwayAndOpen(float cm) {
  long target_ticks = (long)(fabs(cm) * TICKS_PER_CM);
  int grip_deg = GRIP_CLOSED_DEG;                         // gripper starts closed
  int dir = (GRIP_OPEN_DEG > GRIP_CLOSED_DEG) ? 1 : -1;   // which way is "open"
  unsigned long last_servo_ms = millis();

  resetPID();
  long start_l = enc_l.read();
  long start_r = enc_r.read();

  while (true) {
    // 1. Backed up far enough?
    long moved_l = abs(enc_l.read() - start_l);
    long moved_r = abs(enc_r.read() - start_r);
    if ((moved_l + moved_r) / 2 >= target_ticks) break;

    // 2. Open the gripper 1 degree every SERVO_MS_PER_DEG, using millis()
    //    instead of delay() so the wheels never stop being controlled
    if (grip_deg != GRIP_OPEN_DEG && millis() - last_servo_ms >= SERVO_MS_PER_DEG) {
      grip_deg += dir;
      grip_servo.write(grip_deg);
      last_servo_ms = millis();
    }

    // 3. Back up straight: if one wheel gets ahead, slow it and speed up the other
    long sync = (long)(K_SYNC * (moved_l - moved_r));
    updatePID(-(CARRY_SPEED - sync), -(CARRY_SPEED + sync));
  }
  stopMotors();
  grip_servo.write(GRIP_OPEN_DEG);   // make sure it ends fully open
}


/**
 * Turn in place to face a heading in the play pen, the short way around.
 * Uses the dead-reckoning heading (robot_pose.theta). Keeps both wheels
 * moving the same amount in opposite directions (K_SYNC), so the robot
 * turns around its center instead of drifting sideways.
 * @param target_deg  heading to face [deg]: 0 = +x, 90 = +y, 180 = -x, -90 = -y
 */
void turnToHeading(float target_deg) {
  resetPID();
  long start_l = enc_l.read();
  long start_r = enc_r.read();

  while (true) {
    // Heading error, wrapped to -180..180 so it always turns the short way
    float err_deg = target_deg - robot_pose.theta * 180.0 / PI;
    while (err_deg >  180.0) err_deg -= 360.0;
    while (err_deg < -180.0) err_deg += 360.0;

    if (fabs(err_deg) < TURN_TOL_DEG) break;    // facing it: done

    // Far off -> fast, nearly there -> slow, but never in the "stuck" zone
    long turn = (long)(K_TURN * err_deg);
    if (turn > 0) turn = constrain(turn, ALIGN_MIN, TURN_SPEED);
    else          turn = constrain(turn, -TURN_SPEED, -ALIGN_MIN);

    // In a perfect spin the wheels move equal amounts in opposite directions,
    // so their travels add up to 0. If not, nudge both wheels to even it out.
    long imbalance = (enc_l.read() - start_l) + (enc_r.read() - start_r);
    long sync = (long)(K_SYNC * imbalance);
    updatePID(-turn - sync, turn - sync);       // + turn = counterclockwise
  }
  stopMotors();
}