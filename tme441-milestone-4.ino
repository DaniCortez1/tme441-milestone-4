/* TME 441
*  Milestone 4 - Putting it all together
*  @author Matthew Ford - original code, Team 8 - updated code
*  @version 2026
*
*  Task: 2-4 cubes with April tags sit inside a 150 x 150 cm play pen. Starting
*  at the corner (0, 0) facing +x, the robot finds each cube, carries it out of
*  the pen by the shortest path, flips it upside down, then returns home.
*
*  Search plan:
*    1. Scan from the start corner (the whole pen is within 0-90 deg of it).
*    2. After that, go around the scan points (center, then the middle of each
*       quarter of the pen) and look all the way around from each one.
*    3. As soon as a scan sees a cube: drive to it, grab and lift it, carry it
*       straight out the nearest edge, flip it upside down, set it down, let
*       go, back away. Then come back to the SAME scan point and look again.
*    4. When a full pass over every scan point finds nothing new, drive home
*       to (0, 0) and turn to face +x.
*
*  Tabs:
*    tme441-milestone-4 - SETTINGS (all measurements) + the main program
*    motor_control.h    - motors, encoders, PI speed controller, dead reckoning
*    sensors.ino        - camera (HuskyLens): where is a tag?
*    navigation.ino     - scanForBlock(), approachTag(), faceTag()
*    driving.ino        - driveDistance(), turnToHeading()
*    arm.ino            - gripper, lift, and flip moves
*/
#include "motor_control.h"
#include "HUSKYLENS.h"
#include <Servo.h>
#include <Stepper.h>

// ======================================================================
//  SETTINGS: every pin, angle, and measurement is here
//  (TICKS_PER_CM and TRACK_WIDTH_CM are in motor_control.h)
// ======================================================================

// Pins
const int GRIP_SERVO_PIN = 13;     // gripper servo signal

// Stepper pins, in the order the Stepper library needs: IN1, IN3, IN2, IN4
const int FLIP_PIN_1 = 53, FLIP_PIN_2 = 47, FLIP_PIN_3 = 51, FLIP_PIN_4 = 49;   // found by testing
const int LIFT_PIN_1 = 44, LIFT_PIN_2 = 50, LIFT_PIN_3 = 46, LIFT_PIN_4 = 48;   // found by testing

// Play pen
const float PEN_SIZE_CM = 150.0;   // the pen is PEN_SIZE_CM x PEN_SIZE_CM
const int   MAX_BLOCKS  = 4;       // at most this many cubes in the pen
const int   MAX_ROUNDS  = 30;      // give up after this many scans (empty scans count too)

// Tags and camera
const float TAG_HEIGHT_CM  = 7.8;    // HuskyLens box height around the tag, found from 3 test distances [cm]
const float FOCAL_PX       = 212.0;  // focal length [px]
const float RANGE_C        = -3.0;   // constant distance correction [cm]
const float X_CENTER_PX    = 145.0;  // pixel column that points straight ahead 
const float CAM_FORWARD_CM = 8.0;    // camera lens is this far ahead of the axle [cm]
const float CAM_RIGHT_CM   = -4.5;   // tuned by testing: camera offset from the gripper's center line [cm] 

// Scan (stop-and-look: turn a step, stand still, look, repeat)
const long  SCAN_SPEED      = 300;   // turn speed between looks [ticks/s]
const long  ALIGN_MIN       = 250;   // slowest smooth turn speed (line-up and turns) [ticks/s]
const float CORNER_SCAN_DEG = 100.0; // from the corner, the whole pen is within 0-90 deg
const float CENTER_SCAN_DEG = 360.0; // from a scan point, one full turn
const float SCAN_STEP_DEG   = 30.0;  // turn this far between looks (camera sees about 60 deg) [deg]
const int   LOOK_FRAMES     = 8;     // camera frames to check at each stop
const unsigned long SCAN_SETTLE_MS = 200;   // wait this long after stopping before looking [ms]

// Scan points: where the robot goes to look, in this order: center, then the
// middle of each quarter of the pen, far side first (the start corner is
// already covered by the first scan). It goes round and round these points,
// and only gives up after a full pass where none of them sees a cube.
const int   NUM_SCAN_POINTS = 5;
const float SCAN_X_CM[NUM_SCAN_POINTS] = {75.0, 112.5, 112.5,  37.5, 37.5};
const float SCAN_Y_CM[NUM_SCAN_POINTS] = {75.0,  37.5, 112.5, 112.5, 37.5};

// Gripper angles [deg]
const int GRIP_OPEN_DEG    = 90;   // jaws wide open
const int GRIP_CLOSED_DEG  = 15;   // jaws holding the cube (lower = tighter)
const int SERVO_MS_PER_DEG = 10;   // pause per degree while the servo moves [ms]

// Steppers (both are 28BYJ-48)
const int STEPS_PER_REV = 2048;    // with its 64:1 gearbox

// Lift (stepper winch). Arm must start DOWN with the rope just snug.
const int LIFT_STEPS       = 800;  // steps to wind the rope from arm down to cube off the floor  
const int LIFT_STEPPER_RPM = 8;    // slower = more torque for lifting

// Flip (stepper)
const int FLIP_STEPPER_RPM = 10;   // stalls above ~15 RPM
const int FLIP_DEG         = 180;  // flip the cube upside down

// Approach (camera steers, then line up, then drive the camera distance)
const float GRAB_REACH_CM  = 8.0;    // tuned by testing: final drive = camera range - this [cm]
const long  FAST_SPEED     = 500;    // speed while the cube is far away [ticks/s]
const long  APPROACH_SPEED = 300;    // speed for the last part [ticks/s]
const float SLOW_RANGE_CM  = 30.0;   // switch to APPROACH_SPEED this close to the cube [cm]
const long  RAMP_STEP      = 25;     // biggest speed change per loop [ticks/s] (smooth start)
const float K_STEER        = 4.0;    // steering per degree of heading [(ticks/s)/deg]
const int   APPROACH_MAX_MISSES = 30;   // frames in a row without the tag before stopping (~1.5 s)
const unsigned long APPROACH_TIMEOUT_MS = 30000;
const float ALIGN_RANGE_CM  = 35.0;  // stop driving and line up this far from the cube [cm]
const float FINE_TOL_DEG    = 1.5;   // lined up when the gripper is within this angle [deg]
const unsigned long FACE_TIMEOUT_MS = 8000;   // stop trying to line up after this [ms]
const float MAX_BACKUP_CM   = 15.0;  // while lining up, back up at most this far to find the tag [cm]

// Removing a cube
const float CUBE_AHEAD_CM      = 21.0;  // axle to the CENTER of a held cube [cm] (17 to its near face + 3.8)
const float CUBE_HALF_CM       = 3.8;   // half the cube's width [cm]
const float OUTSIDE_MARGIN_CM  = 12.0;   // set the cube down this far past the boundary [cm]
const float BACK_OUT_CM        = 20.0;  // back away from the dropped cube this far [cm]

// Turning and driving
const long  TURN_SPEED   = 400;    // fastest turn when turning to a heading [ticks/s] (slower = less slip)
const float K_TURN       = 15.0;   // turn speed per degree of heading error [(ticks/s)/deg]
const float TURN_TOL_DEG = 1.0;    // facing the heading within this angle [deg]
const long  CARRY_SPEED  = 400;    // driving speed for driveDistance() [ticks/s]
const float K_SYNC       = 2.0;    // keeps both wheels at the same distance = straight line

// Debug
const bool STEP_BY_STEP = false;    // true = wait for Enter before each step (false for the real run)
const bool SCAN_DEBUG   = true;    // true = print what the camera sees


// ======================================================================
//  Shared types and objects
// ======================================================================

// Everything rangeAndHeadingToTag() works out about a tag
struct TagPose {
  int   status;    // 1 = found, 0 = not in this frame, -1 = camera error
  float x;         // tag center in the image [px] (0-320)
  float h;         // tag height in the image [px]
  float depth;     // straight-ahead distance from the camera lens [cm]
  float lateral;   // sideways offset from the GRIPPER's center line [cm], + = left
  float range;     // straight-line distance from the axle [cm]
  float heading;   // angle to turn so the gripper faces the tag [deg], + = left
  int   id;        // tag ID (filled in by closestNewTagInView())
};

HUSKYLENS cam;
Servo grip_servo;
Stepper flip_stepper(STEPS_PER_REV, FLIP_PIN_1, FLIP_PIN_2, FLIP_PIN_3, FLIP_PIN_4);
Stepper lift_stepper(STEPS_PER_REV, LIFT_PIN_1, LIFT_PIN_2, LIFT_PIN_3, LIFT_PIN_4);

// Tags of cubes already removed (the camera can still see them outside the pen)
int removed_ids[MAX_BLOCKS];
int num_removed = 0;

// Functions from the other tabs
TagPose rangeAndHeadingToTag(int tag_id);       // sensors.ino
TagPose closestNewTagInView();                  // sensors.ino
int     scanForBlock(float max_turn_deg, float &heading_deg);   // navigation.ino
int     approachTag(int tag_id);                // navigation.ino
int     faceTag(int tag_id);                    // navigation.ino
void    driveDistance(float cm);                // driving.ino
void    turnToHeading(float target_deg);        // driving.ino
void    closeGripper();                         // arm.ino
void    openGripper();                          // arm.ino
void    liftArm();                              // arm.ino
void    lowerArm();                             // arm.ino
void    flipGripper(int degrees);               // arm.ino
void    releaseFlipStepper();                   // arm.ino
void    waitForEnter(const char *step_name);    // below


// ======================================================================
//  Main program
// ======================================================================
int main() {
  init();
  Serial.begin(115200);   // to the computer
  Serial3.begin(9600);    // to the HuskyLens
  initMotors();

  // Gripper starts open. Write BEFORE attach so it doesn't jump.
  grip_servo.write(GRIP_OPEN_DEG);
  grip_servo.attach(GRIP_SERVO_PIN, 500, 2500);

  flip_stepper.setSpeed(FLIP_STEPPER_RPM);
  lift_stepper.setSpeed(LIFT_STEPPER_RPM);

  while (!cam.begin(Serial3)) {
    Serial.println("HuskyLens not found. Check wiring and Protocol Type = Serial 9600.");
    delay(500);
  }
  cam.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
  delay(1000);

  Serial.println("Milestone 4 ready. Robot at (0, 0) facing +x, arm down, gripper level.");
  if (!STEP_BY_STEP) delay(3000);   // real run: 3 s to get hands clear

  // ======================================================================
  //  FIND AND REMOVE CUBES until a full pass over the scan points finds nothing
  // ======================================================================
  int point       = 0;    // which scan point to look from next (index into SCAN_X_CM)
  int empty_scans = 0;    // scan points in a row that found nothing

  for (int round_num = 1; round_num <= MAX_ROUNDS && num_removed < MAX_BLOCKS; round_num++) {
    Serial.print("===== Round "); Serial.print(round_num); Serial.println(" =====");

    // ---- 1. Look for a cube that hasn't been removed ----
    int   tag_id;
    float tag_heading_deg = 0;   // which way the cube is [deg]
    if (round_num == 1) {
      // First look is from the start corner
      waitForEnter("scan from the corner");
      tag_id = scanForBlock(CORNER_SCAN_DEG, tag_heading_deg);
    } else {
      // Drive to the current scan point (turn toward it, then straight)
      float dx = SCAN_X_CM[point] - robot_pose.x;
      float dy = SCAN_Y_CM[point] - robot_pose.y;
      float dist = sqrt(dx * dx + dy * dy);
      Serial.print("going to scan point "); Serial.println(point);
      waitForEnter("drive to the scan point");
      if (dist > 2.0) {
        turnToHeading(atan2(dy, dx) * 180.0 / PI);
        driveDistance(dist);
      }
      waitForEnter("scan all the way around");
      tag_id = scanForBlock(CENTER_SCAN_DEG, tag_heading_deg);
    }

    if (tag_id == -2) {
      Serial.println("Camera error. Halting.");
      stopMotors();
      while (true) {}
    }
    if (tag_id == 0) {
      if (round_num > 1) {                          // (the corner scan doesn't count)
        empty_scans++;
        point = (point + 1) % NUM_SCAN_POINTS;      // nothing here: next scan point
      }
      if (empty_scans >= NUM_SCAN_POINTS) {         // a full pass found nothing: pen is clear
        Serial.println("No more cubes in the pen.");
        break;
      }
      continue;
    }
    empty_scans = 0;   // found one: after removing it, look again from this same scan point

    // Turn to the cube and point the gripper right at it
    waitForEnter("turn to the cube");
    turnToHeading(tag_heading_deg);
    if (faceTag(tag_id) != 1) {
      Serial.println("Couldn't find the cube again. Scanning again.");
      continue;
    }
    Serial.print("Found tag "); Serial.println(tag_id);

    // ---- 2. Drive toward the cube (camera steers) ----
    waitForEnter("drive toward the cube");
    if (approachTag(tag_id) != 1) {
      Serial.println("Approach failed. Scanning again.");
      continue;
    }

    // ---- 3. Line up exactly with the cube ----
    waitForEnter("line up with the cube");
    if (faceTag(tag_id) != 1) {
      Serial.println("Line-up failed. Scanning again.");
      continue;
    }

    // ---- 4. Drive straight in, using the camera's distance ----
    waitForEnter("drive straight in");
    TagPose p = rangeAndHeadingToTag(tag_id);
    for (int i = 0; i < 20 && p.status != 1; i++) {
      p = rangeAndHeadingToTag(tag_id);         // missed frame: try again (up to 20 frames)
    }
    if (p.status != 1) {
      Serial.println("Lost the tag before the final drive. Scanning again.");
      continue;
    }
    Serial.print("final: driving "); Serial.print(p.range - GRAB_REACH_CM); Serial.println(" cm");
    driveDistance(p.range - GRAB_REACH_CM);

    // ---- 5. Grab and lift ----
    waitForEnter("grab and lift the cube");
    closeGripper();
    liftArm();

    // ---- 6. Which edge of the pen is closest to the cube? ----
    // The cube is CUBE_AHEAD_CM in front of the axle, in the direction the robot faces
    float cube_x = robot_pose.x + CUBE_AHEAD_CM * cos(robot_pose.theta);
    float cube_y = robot_pose.y + CUBE_AHEAD_CM * sin(robot_pose.theta);

    float exit_deg  = 180.0;   float exit_dist = cube_x;            // left edge   (x = 0)
    if (PEN_SIZE_CM - cube_x < exit_dist) { exit_dist = PEN_SIZE_CM - cube_x; exit_deg =   0.0; }  // right  (x = 150)
    if (cube_y < exit_dist)               { exit_dist = cube_y;               exit_deg = -90.0; }  // bottom (y = 0)
    if (PEN_SIZE_CM - cube_y < exit_dist) { exit_dist = PEN_SIZE_CM - cube_y; exit_deg =  90.0; }  // top    (y = 150)

    Serial.print("cube at x = "); Serial.print(cube_x);
    Serial.print("  y = ");       Serial.print(cube_y);
    Serial.print("  -> nearest edge is "); Serial.print(exit_dist);
    Serial.print(" cm away, heading "); Serial.println(exit_deg);

    waitForEnter("turn toward the nearest edge");
    turnToHeading(exit_deg);

    // ---- 7. Carry the cube out: its near face must pass the edge, plus a margin ----
    float axle_to_edge;                          // axle's distance to that edge, now that we face it
    if      (exit_deg ==   0.0) axle_to_edge = PEN_SIZE_CM - robot_pose.x;
    else if (exit_deg == 180.0) axle_to_edge = robot_pose.x;
    else if (exit_deg ==  90.0) axle_to_edge = PEN_SIZE_CM - robot_pose.y;
    else                        axle_to_edge = robot_pose.y;

    float carry_cm = axle_to_edge - (CUBE_AHEAD_CM - CUBE_HALF_CM) + OUTSIDE_MARGIN_CM;
    if (carry_cm < 0) carry_cm = 0;              // cube already outside

    waitForEnter("carry the cube out of the pen");
    Serial.print("carrying "); Serial.print(carry_cm); Serial.println(" cm");
    driveDistance(carry_cm);

    // ---- 8. Flip it upside down and set it down (flip motor stays ON to hold the angle) ----
    waitForEnter("flip the cube and set it down");
    flipGripper(FLIP_DEG);
    lowerArm();                                  // cube rests on the floor, still in the jaws

    // ---- 9. Let go FIRST, then back away ----
    waitForEnter("let go of the cube");
    openGripper();                               // jaws fully open while standing still
    delay(300);                                  // let the cube settle
    releaseFlipStepper();                        // gripper is empty: OK to turn the flip motor off

    waitForEnter("back away from the cube");
    driveDistance(-BACK_OUT_CM);                 // back up, leaving the cube where it is

    // ---- 10. Reset the arm: close the jaws, lift, turn back to level, lower, open ----
    waitForEnter("reset the arm");
    closeGripper();                              // tuck the jaws in before turning
    liftArm();                                   // raise so the jaws clear the floor while turning
    flipGripper(-FLIP_DEG);                      // gripper back to level
    releaseFlipStepper();
    lowerArm();
    openGripper();                               // open, ready for the next cube

    // Remember this cube so the camera ignores it from now on
    removed_ids[num_removed] = tag_id;
    num_removed++;
    Serial.print("Removed tag "); Serial.print(tag_id);
    Serial.print(" ("); Serial.print(num_removed); Serial.println(" so far)");
  }

  // ======================================================================
  //  GO HOME: drive back to (0, 0), then face +x
  // ======================================================================
  float dx = 0.0 - robot_pose.x;
  float dy = 0.0 - robot_pose.y;
  float dist = sqrt(dx * dx + dy * dy);

  waitForEnter("return to the start");
  if (dist > 2.0) {
    turnToHeading(atan2(dy, dx) * 180.0 / PI);
    driveDistance(dist);
  }
  turnToHeading(0.0);

  Serial.print("Done. Removed "); Serial.print(num_removed); Serial.println(" cube(s).");
  waitForEnter("finished");
  stopMotors();
  while (true) {}
}


/**
 * Print the robot's position and the name of the next step. If STEP_BY_STEP
 * is on, wait until something is sent from the Serial Monitor.
 * @param step_name  text describing the next step
 */
void waitForEnter(const char *step_name) {
  Serial.print("pose: x = ");   Serial.print(robot_pose.x);
  Serial.print("  y = ");       Serial.print(robot_pose.y);
  Serial.print("  theta = ");   Serial.print(robot_pose.theta * 180.0 / PI);
  Serial.println(" deg");

  Serial.print("NEXT STEP -> ");
  Serial.println(step_name);
  if (!STEP_BY_STEP) return;

  Serial.println("  type any letter and press Enter to run it");
  while (Serial.available() == 0) {}             // wait for input
  delay(50);                                     // let the rest of the line arrive
  while (Serial.available() > 0) Serial.read();  // throw it away
}