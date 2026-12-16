# TME 441 Milestone 4: Clear the Play Pen

**Team:** Team 8 - Doody Cycle
**Members:** Dani Cortez, Diandra Rodriguez, Mitchell Thornon

## The challenge
Four 3" cubes with AprilTags on every face are placed randomly inside a
150 cm x 150 cm play pen. Starting at the corner (0, 0) facing +x, the robot must
find every cube, carry each one out of the pen by the shortest path, flip it
upside down, and then return to its starting position and heading.

## Our solution

### Hardware
- **Drive:** two DC motors with wheel encoders, controlled by a PI wheel-speed controller.
- **Camera:** HuskyLens in Tag Recognition mode finds the cubes and measures their distance and direction.
- **Gripper:** a 3D-printed two-jaw gripper. One SG90 servo turns a pair of meshed gears so both jaws close evenly on the cube.
- **Lift:** a 28BYJ-48 stepper winds a rope that tilts the arm back on a hinge, lifting the cube off the floor.
- **Flip:** a second 28BYJ-48 stepper rotates the whole gripper 180° so the cube ends up upside down.

### How the robot knows where it is (dead reckoning)
Every 20 ms, `updatePID()` reads both wheel encoders and updates the robot's
position (x, y) and heading (theta) using the midpoint method. The heading is
calculated from the total encoder difference since the start, so small errors
don't pile up. The robot uses this position to find the nearest edge, move
between scan points, and drive home.

### How it finds a cube (camera math)
The HuskyLens reports each tag's height and position in pixels. Using similar
triangles, `rangeAndHeadingToTag()` turns that into the distance and angle from
the robot. The camera sits off to one side of the gripper, so the math corrects
for that offset and aims the **gripper**, not the camera, at the cube.

### The run
```mermaid
flowchart TD
    A[Start at corner 0,0 facing +x] --> B[Scan from the corner]
    B --> C{Cube seen?}
    C -- yes --> D[Turn to it and line up]
    D --> E[Drive toward it, camera steers]
    E --> F[Stop 35 cm away, line up again]
    F --> G[Drive straight in, grab, lift]
    G --> H[Turn to the nearest edge, carry it out]
    H --> I[Flip 180, set down, let go, back away]
    I --> J[Reset the arm, remember the tag]
    J --> K[Scan again from the same scan point]
    K --> C
    C -- no --> L{Full pass of all scan points found nothing?}
    L -- no --> M[Drive to the next scan point and scan]
    M --> C
    L -- yes --> N[Drive home to 0,0 and face +x]
```

**Searching:** the robot looks around in 30° steps, stopping to look at each step
so the camera gets sharp images. It goes after the first cube it sees. It scans
from the corner first, then from five scan points (the center, then the middle
of each quarter of the pen). It only goes home after a full pass of every scan
point finds nothing new. Removed cubes are remembered by tag ID so the camera
ignores them outside the pen.

**Approaching:** the camera steers the robot toward the cube until it is about
35 cm away. It then stops and turns in place to line up precisely, then drives
straight in the distance the camera measured.

**Removing:** with the cube lifted, the robot works out which of the four edges
is closest to the cube, turns to face it, and drives until the cube is fully
past the line. It flips the cube 180°, lowers it, opens the jaws while standing
still, then backs away.

## Files
| File | What it does |
|---|---|
| `tme441-milestone-4.ino` | All settings (pins, measurements, tuning values) and the main step-by-step program |
| `motor_control.h` | Motor pins, encoders, PI wheel-speed controller, and dead reckoning |
| `sensors.ino` | Camera math: distance and direction to a tag; closest new tag in view |
| `navigation.ino` | `scanForBlock()`, `approachTag()`, `faceTag()` |
| `driving.ino` | `driveDistance()` (straight, with wheel sync) and `turnToHeading()` |
| `arm.ino` | Gripper open/close, lift, lower, and flip |

## Tuning and calibration
| Value | Setting | How we found it |
|---|---|---|
| Tag size | `TAG_HEIGHT_CM = 7.8` | Fit to camera readings at 3 measured distances |
| Camera offset | `CAM_RIGHT_CM` | Adjusted until cubes landed centered in the jaws |
| Track width | `TRACK_WIDTH_CM = 17.2` | Spin test: four quarter turns should end facing the start |
| Ticks per cm | `TICKS_PER_CM = 64.09` | Drive test: 100 cm commanded, 100.25 cm measured |
| Final drive | `GRAB_REACH_CM` | Adjusted until the cube sat fully in the jaws |

## Running it
1. Place the robot at the corner (0, 0) facing +x, with the arm down, the rope snug, and the gripper level.
2. Set `STEP_BY_STEP = false` and `SCAN_DEBUG = false` for a real run, then upload.
3. Turn on the battery. The robot waits 3 seconds, then runs on its own.

For testing, set `STEP_BY_STEP = true`. The robot then waits for Enter in the
Serial Monitor (115200 baud) before each step and prints its position.
