/* arm.ino
*  Gripper (servo), lift (stepper winch), and flip (stepper) moves.
*/

/**
 * Close the jaws on the cube, from GRIP_OPEN_DEG to GRIP_CLOSED_DEG,
 * one degree at a time so the jaws don't slam the cube.
 * Assumes the gripper starts open.
 */
void closeGripper() {
  int dir = (GRIP_CLOSED_DEG > GRIP_OPEN_DEG) ? 1 : -1;
  for (int deg = GRIP_OPEN_DEG; deg != GRIP_CLOSED_DEG; deg += dir) {
    grip_servo.write(deg);
    delay(SERVO_MS_PER_DEG);
  }
  grip_servo.write(GRIP_CLOSED_DEG);
}

/**
 * Open the jaws, from GRIP_CLOSED_DEG to GRIP_OPEN_DEG,
 * one degree at a time. Assumes the gripper starts closed.
 */
void openGripper() {
  int dir = (GRIP_OPEN_DEG > GRIP_CLOSED_DEG) ? 1 : -1;
  for (int deg = GRIP_CLOSED_DEG; deg != GRIP_OPEN_DEG; deg += dir) {
    grip_servo.write(deg);
    delay(SERVO_MS_PER_DEG);
  }
  grip_servo.write(GRIP_OPEN_DEG);
}

/**
 * Lift the arm by winding the rope onto the lift stepper's spool.
 * The arm must start down with the rope just snug.
 */
void liftArm() {
  lift_stepper.step(LIFT_STEPS);
}

/**
 * Lower the arm by unwinding the same number of steps.
 * Gravity pulls the arm down as the rope lets out.
 */
void lowerArm() {
  lift_stepper.step(-LIFT_STEPS);
}

/**
 * Rotate the gripper about its horizontal axis with the flip stepper.
 * @param degrees  rotation [deg]; + and - turn opposite ways
 */
void flipGripper(int degrees) {
  long steps = (long)degrees * STEPS_PER_REV / 360;   // 90 deg = 512 steps
  flip_stepper.step(steps);
}

/**
 * Turn off all four flip stepper coils to save power. The gearbox holds
 * the gripper in place without power.
 */
void releaseFlipStepper() {
  digitalWrite(FLIP_PIN_1, LOW);
  digitalWrite(FLIP_PIN_2, LOW);
  digitalWrite(FLIP_PIN_3, LOW);
  digitalWrite(FLIP_PIN_4, LOW);
}