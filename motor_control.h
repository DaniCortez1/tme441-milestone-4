#pragma once
#include <Arduino.h>
#include <Encoder.h>

/* motor_control.h
*  Lowest level: motor pins, wheel encoders, the PI wheel-speed controller,
*  and dead reckoning (robot position and heading from the encoders).
*  Changed for Milestone 3: I_MAX_PWM raised from 120 to 200 (robot is heavier with the arm).
*  Changed for Milestone 4: dead reckoning added to updatePID().
*/

// ======================================================================
//  Robot measurements (used by the controller and dead reckoning)
// ======================================================================
const float TICKS_PER_CM   = 64.0884901332;  // encoder ticks per cm of wheel travel
const float TRACK_WIDTH_CM = 17.2;           // distance between the wheels [cm]

// ======================================================================
//  Motor pins (H-bridge: two direction pins + one PWM speed pin per motor)
// ======================================================================
#define RMOTOR 0
#define RMOTOR_DIR_A 8
#define RMOTOR_DIR_B 7
#define RMOTOR_SPD 9

#define LMOTOR 1
#define LMOTOR_DIR_A 11
#define LMOTOR_DIR_B 12
#define LMOTOR_SPD 10

// ======================================================================
//  Speed controller settings (PI control: no derivative term)
// ======================================================================
#define PID_INT 20          // controller update interval [ms]

const float K_P = 0.15;     // proportional gain [PWM per tick/s of error]
const float K_I = 0.002;    // integral gain

const int MIN_PWM = 60;     // below this the motor can't overcome stiction
const int MAX_PWM = 255;

// Anti-windup: the integral term may add at most this much PWM.
// Without a cap, the integral keeps growing while a wheel is stuck,
// then the wheel lurches forward when it finally breaks free.
const float I_MAX_PWM = 200.0;
const long  I_LIMIT   = (long)(I_MAX_PWM / K_I);

// Controller state
long last_enc_l = 0, last_enc_r = 0;       // encoder counts at the last update
long last_pid_time = 0;                    // time of the last update [ms]
long err_int_l = 0, err_int_r = 0;         // integral of the speed error

// Encoders (count wheel ticks with interrupts)
Encoder enc_r(18, 19);
Encoder enc_l(2, 3);

// ======================================================================
//  NEW: Dead reckoning (where the robot is)
//  Start of the run: robot at the corner (0, 0), facing +x, theta = 0.
//  theta is + counterclockwise (turning left), in radians.
// ======================================================================
struct RobotPose {
  float x;      // X position [cm]
  float y;      // Y position [cm]
  float theta;  // heading [rad], + = counterclockwise
  float s;      // total distance traveled [cm]
};

RobotPose robot_pose = {0, 0, 0, 0};

// Encoder counts at the last pose update. Kept separate from last_enc_l/r
// because resetPID() overwrites those, and any wheel movement in between
// (like coasting after a stop) would be lost from the position.
long pose_enc_l = 0, pose_enc_r = 0;


// ======================================================================
//  Motor output
// ======================================================================

/**
 * Set all six motor driver pins as outputs. Call once at startup.
 */
void initMotors() {
  pinMode(LMOTOR_DIR_A, OUTPUT);
  pinMode(LMOTOR_DIR_B, OUTPUT);
  pinMode(LMOTOR_SPD, OUTPUT);
  pinMode(RMOTOR_DIR_A, OUTPUT);
  pinMode(RMOTOR_DIR_B, OUTPUT);
  pinMode(RMOTOR_SPD, OUTPUT);
}

/**
 * Write the two direction pins and the PWM pin of one motor.
 * @param motor  LMOTOR or RMOTOR
 * @param dir_a  HIGH or LOW for direction pin A
 * @param dir_b  HIGH or LOW for direction pin B
 * @param pwm    speed, 0-255
 */
void setMotorPins(int motor, int dir_a, int dir_b, int pwm) {
  bool left = (motor == LMOTOR);
  digitalWrite(left ? LMOTOR_DIR_A : RMOTOR_DIR_A, dir_a);
  digitalWrite(left ? LMOTOR_DIR_B : RMOTOR_DIR_B, dir_b);
  analogWrite (left ? LMOTOR_SPD   : RMOTOR_SPD,   pwm);
}

/**
 * Run one motor at a set PWM.
 * @param motor  LMOTOR or RMOTOR
 * @param speed  -255 to 255; the sign sets the direction (+ = forward)
 */
void motorOn(int motor, int speed) {
  int s = constrain(speed, -MAX_PWM, MAX_PWM);
  if (s > 0) setMotorPins(motor, HIGH, LOW, s);    // forward
  else       setMotorPins(motor, LOW, HIGH, -s);   // backward
}

/**
 * Turn one motor off.
 * @param motor  LMOTOR or RMOTOR
 */
void motorHalt(int motor) {
  setMotorPins(motor, LOW, LOW, 0);
}


// ======================================================================
//  PI speed controller
// ======================================================================

/**
 * Clear the controller memory so the next move starts clean.
 * Does not touch the robot pose.
 */
void resetPID() {
  err_int_l = 0;
  err_int_r = 0;
  last_enc_l = enc_l.read();
  last_enc_r = enc_r.read();
  last_pid_time = millis();
}

/**
 * Stop both wheels and clear the controller memory.
 */
void stopMotors() {
  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  resetPID();
}

/**
 * PI output for ONE wheel.
 * @param target    wanted speed [ticks/s]
 * @param measured  measured speed [ticks/s]
 * @param err_int   this wheel's integral (updated here)
 * @param dt        time since the last update [ms]
 * @return PWM command (-255..255 after motorOn clamps it)
 */
long piOutput(long target, long measured, long &err_int, long dt) {
  long err = target - measured;

  // Integrate only while we want to move, and cap it (anti-windup)
  if (target != 0) err_int += err * dt;
  else             err_int = 0;
  err_int = constrain(err_int, -I_LIMIT, I_LIMIT);

  long out = (int)(K_P * err) + (int)(K_I * err_int);

  // Minimum PWM so the wheel never sits below its stiction threshold
  if      (target > 0 && out <  MIN_PWM) out =  MIN_PWM;
  else if (target < 0 && out > -MIN_PWM) out = -MIN_PWM;
  else if (target == 0)                  out = 0;
  return out;
}

/**
 * Update both wheel speeds with the PI controller, and update the robot
 * pose (dead reckoning). Call this as often as possible; it only acts every
 * PID_INT ms, and in between the motors keep their last PWM.
 * @param speed_l  wanted left wheel speed [ticks/s], + = forward
 * @param speed_r  wanted right wheel speed [ticks/s], + = forward
 */
void updatePID(long speed_l, long speed_r) {
  long curr_time = millis();
  long dt = curr_time - last_pid_time;
  if (dt < PID_INT) return;

  // Measured speed = ticks since last update / time  [ticks/s]
  long curr_enc_l = enc_l.read();
  long curr_enc_r = enc_r.read();
  long meas_l = (1000 * (curr_enc_l - last_enc_l)) / dt;
  long meas_r = (1000 * (curr_enc_r - last_enc_r)) / dt;

  motorOn(LMOTOR, (int)piOutput(speed_l, meas_l, err_int_l, dt));
  motorOn(RMOTOR, (int)piOutput(speed_r, meas_r, err_int_r, dt));

  last_enc_l = curr_enc_l;
  last_enc_r = curr_enc_r;
  last_pid_time = curr_time;

  // NEW: dead reckoning (equations from the Milestone 4 README)
  float ds_l = (curr_enc_l - pose_enc_l) / TICKS_PER_CM;   // left wheel travel [cm]
  float ds_r = (curr_enc_r - pose_enc_r) / TICKS_PER_CM;   // right wheel travel [cm]
  float ds   = (ds_l + ds_r) / 2.0;                         // robot travel [cm]
  float dtheta = (ds_r - ds_l) / TRACK_WIDTH_CM;            // heading change [rad]

  // Move along the MIDPOINT heading: more accurate while turning
  robot_pose.x += ds * cos(robot_pose.theta + dtheta / 2.0);
  robot_pose.y += ds * sin(robot_pose.theta + dtheta / 2.0);

  // Heading from the TOTAL encoder difference since the start, so small
  // rounding errors don't pile up turn after turn (teacher's method)
  robot_pose.theta = (curr_enc_r - curr_enc_l) / TICKS_PER_CM / TRACK_WIDTH_CM;
  robot_pose.s += ds;

  pose_enc_l = curr_enc_l;
  pose_enc_r = curr_enc_r;
}
