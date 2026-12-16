/* navigation.ino
*  scanForBlock() - look around in steps; stop at the first cube that hasn't been removed
*  approachTag()  - drive toward the cube (camera steers) until ALIGN_RANGE_CM away
*  faceTag()      - turn in place until the gripper points exactly at the tag
*/

/**
 * Look around in steps: stand still, look with the camera for LOOK_FRAMES
 * frames, and as soon as a new cube is seen, stop and report it (the closest
 * one, if more than one is in view at that stop). If not, turn SCAN_STEP_DEG
 * counterclockwise and look again, until it has turned max_turn_deg.
 * Standing still while looking gives sharp frames, so small or far tags
 * aren't missed. The wheels are kept matched while turning (K_SYNC) so the
 * robot turns around its center and doesn't drift.
 * @param max_turn_deg  how far to turn while looking [deg]
 * @param heading_deg   (output) pen heading of the cube that was found [deg]
 * @return tag ID of the cube found, 0 = none seen, -2 = camera error
 */
int scanForBlock(float max_turn_deg, float &heading_deg) {
  float start_theta = robot_pose.theta;

  while (true) {
    // 1. Stand still and look for LOOK_FRAMES frames
    stopMotors();
    delay(SCAN_SETTLE_MS);                       // let the robot stop wobbling
    int   found_id    = 0;                       // closest new cube at this stop (0 = none)
    float found_range = 100000;                  // its distance [cm]
    for (int f = 0; f < LOOK_FRAMES; f++) {
      TagPose p = closestNewTagInView();
      if (p.status == -1) return -2;
      if (p.status == 1 && p.range < found_range) {
        found_range = p.range;
        found_id    = p.id;
        heading_deg = robot_pose.theta * 180.0 / PI + p.heading;   // which way it is in the pen
      }
    }

    // 2. Saw a cube? Go get it right away
    if (found_id > 0) {
      if (SCAN_DEBUG) {
        Serial.print("scan: found tag "); Serial.print(found_id);
        Serial.print(" at "); Serial.print(found_range);
        Serial.print(" cm, heading "); Serial.println(heading_deg);
      }
      return found_id;
    }

    // 3. Looked all the way around and saw nothing? Give up
    float turned_deg = fabs(robot_pose.theta - start_theta) * 180.0 / PI;
    if (turned_deg >= max_turn_deg) return 0;

    // 4. Turn the next SCAN_STEP_DEG counterclockwise, keeping the wheels
    //    matched (their travels should add to 0) so the robot doesn't drift
    float step_start = robot_pose.theta;
    resetPID();
    long start_l = enc_l.read();
    long start_r = enc_r.read();
    while (fabs(robot_pose.theta - step_start) * 180.0 / PI < SCAN_STEP_DEG) {
      long imbalance = (enc_l.read() - start_l) + (enc_r.read() - start_r);
      long sync = (long)(K_SYNC * imbalance);
      updatePID(-SCAN_SPEED - sync, SCAN_SPEED - sync);
    }
  }
}


/**
 * Drive toward a cube, steering with the camera, and stop ALIGN_RANGE_CM
 * away so the robot can line up precisely before going in. If the camera
 * loses the tag, stop anyway: faceTag() backs up and finds it again.
 * @param tag_id  tag on the cube to drive to
 * @return 1 = stopped near the cube, -1 = timeout, -2 = camera error
 */
int approachTag(int tag_id) {
  resetPID();
  unsigned long start_ms = millis();
  long speed_cmd = 0;      // forward speed [ticks/s]
  long steer     = 0;      // steering correction [ticks/s], + = veer left
  int  misses    = 0;      // camera frames in a row without the tag

  while (true) {
    // 1. Camera: where is the tag?
    TagPose p = rangeAndHeadingToTag(tag_id);
    if (p.status == -1) { stopMotors(); return -2; }

    long speed_goal = APPROACH_SPEED;
    if (p.status == 1) {
      misses = 0;
      if (p.range <= ALIGN_RANGE_CM) {               // close enough: stop and line up next
        stopMotors();
        Serial.print("approach: stopped at range "); Serial.println(p.range);
        return 1;
      }
      steer = (long)(K_STEER * p.heading);           // tag to the left -> veer left
      if (p.range > SLOW_RANGE_CM) speed_goal = FAST_SPEED;
    } else {
      misses++;
      steer = 0;                                     // missed a frame: go straight
      if (misses >= APPROACH_MAX_MISSES) {           // lost it: stop, faceTag() will find it
        stopMotors();
        Serial.println("approach: lost the tag, stopping to line up");
        return 1;
      }
    }

    // 2. Taking too long?
    if (millis() - start_ms > APPROACH_TIMEOUT_MS) {
      stopMotors();
      return -1;
    }

    // 3. Change speed gently, then drive. Steering is at most half the
    //    forward speed, so it curves instead of pivoting.
    if (speed_cmd < speed_goal) speed_cmd = min(speed_cmd + RAMP_STEP, speed_goal);
    else                        speed_cmd = max(speed_cmd - RAMP_STEP, speed_goal);
    long s = constrain(steer, -speed_cmd / 2, speed_cmd / 2);
    updatePID(speed_cmd - s, speed_cmd + s);
  }
}


/**
 * Turn in place until the gripper points at the tag within FINE_TOL_DEG.
 * If the tag is out of view (too close or off to the side), back up slowly
 * until the camera can see it again.
 * @param tag_id  tag on the cube
 * @return 1 = lined up (or timed out close to it), -1 = backed up MAX_BACKUP_CM
 *         and still can't see it, -2 = camera error
 */
int faceTag(int tag_id) {
  resetPID();
  unsigned long start_ms = millis();
  long start_l = enc_l.read();
  long start_r = enc_r.read();
  int misses = 0;          // frames in a row without the tag

  while (true) {
    TagPose p = rangeAndHeadingToTag(tag_id);
    if (p.status == -1) { stopMotors(); return -2; }

    // 1. Can't see the tag: after a few missed frames, back up slowly
    if (p.status == 0) {
      misses++;
      float backed_cm = ((start_l - enc_l.read()) + (start_r - enc_r.read())) / 2.0 / TICKS_PER_CM;
      if (backed_cm > MAX_BACKUP_CM) { stopMotors(); return -1; }

      if (misses >= 3) updatePID(-APPROACH_SPEED, -APPROACH_SPEED);   // straight back
      else             updatePID(0, 0);                               // one missed frame: hold
      continue;
    }
    misses = 0;

    if (SCAN_DEBUG) {
      Serial.print("face: range = ");  Serial.print(p.range);
      Serial.print(" heading = ");     Serial.println(p.heading);
    }

    // 2. Lined up, or tried long enough: done
    if (fabs(p.heading) < FINE_TOL_DEG || millis() - start_ms > FACE_TIMEOUT_MS) {
      stopMotors();
      return 1;
    }

    // 3. Turn slowly toward the tag (+ heading = tag to the left = turn left)
    long turn = (p.heading > 0) ? ALIGN_MIN : -ALIGN_MIN;
    updatePID(-turn, turn);
  }
}