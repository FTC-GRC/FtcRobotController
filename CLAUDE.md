# Team context for Claude

FTC robot code for the 2026-2027 season, **BIOBUZZ** (manual version TU10). Team repo: `FTC-GRC/FtcRobotController`.
All team code is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

The person working with you is a student on the team, not the main coder. Explain things plainly, keep answers short,
and flag anything risky before a competition. Time before events is usually very short: prefer simple, safe changes
over clever ones.

## Branches
- `Attila`: the team's working branch. Don't change it directly.
- `fix/field-centric-drive`: this branch. It has the fixes and the new auto described below. It hasn't been merged
  into `Attila` yet and **hasn't been tested on the robot** at the time of writing.

## Build setup (Windows)
- Android Gradle Plugin 8.13.2 and Gradle 9.1.0, so the build **needs JDK 17+**. Use Android Studio's bundled JBR
  (JDK 21): Settings > Build Tools > Gradle > Gradle JDK = the bundled `jbr` / `GRADLE_LOCAL_JAVA_HOME`.
  Don't use a non-LTS JDK such as Java 20.
- Command line: set `JAVA_HOME` to `C:\Program Files\Android\Android Studio\jbr`, then run
  `./gradlew :TeamCode:assembleDebug`.
- `local.properties` (with `sdk.dir`) is gitignored; Android Studio creates it.
- If Android Studio offers to upgrade Gradle or the Android Gradle plugin, **decline**.
- FTC SDK 12.0, so the Driver Station app should also be 12.0.
- Do the first build with internet, because Gradle downloads its dependencies then.
- Clone into a short path. Long Windows paths break git and Gradle.

## Robot hardware (robot configuration names must match exactly)
| Name | Device | Notes |
|---|---|---|
| `LF` `RF` `LR` `RR` | drive motors (mecanum) | left FORWARD, right REVERSE, BRAKE, RUN_USING_ENCODER |
| `DE` | goBILDA Pinpoint | offsets (0, 32) mm (from CAD, see below), goBILDA 4-bar pods, forward pod FORWARD, strafe pod REVERSED (checked on the robot 2026-12-03) |
| `IN` | intake motor | REVERSE (teleop, flipped back 2026-12-03) |
| `RT` | transfer motor | REVERSE |
| `PS` | shooter motor (DcMotorEx) | REVERSE, own PIDF loop (kF 0.00051, kP 0.0005), **3300 RPM**, 28 CPR |
| `PR` | turret servo (Swyft, continuous) | REVERSE (`Turret.SERVO_DIRECTION`) |
| `PE` | turret through-bore encoder on a motor port | 8192 CPR, 59T turret gear / 30T encoder gear = 1.967 |
| `PH` | pollen holder servo | HOLD 0.0 / RELEASE 0.5 |

Robot size: about 45 x 45 cm (17.7 in). The robot will have odometry pods.

## Code overview
- `BetterWithoutLL.java`: **TeleOp "BWLL"**, the main teleop. Classes in the same file: `Control` (all button
  mapping), `Drive`, `Intake`, `PollenShooter`, `PollenHolder`, `Telemetry`.
  - `Drive.USE_PEDRO = false` (default): the hand-written mecanum drive that has actually run on the robot.
    `true` switches to Pedro teleop, which is untested.
  - `Drive.ENABLE_DRIVE_TO_TARGET = false`: the Y-button Pedro path. Keep it off until Pedro is tuned.
  - Share/Back (PS4 Share, PS5 Create, Xbox View) toggles field-relative / robot-relative. A resets the field heading.
  - `HEADING_SIGN`: set to -1 if field-relative feels mirrored.
  - gamepad2: R1 selects a shooter gain, D-pad up/down changes it (live PIDF tuning).
- `SimpleAuto.java`: **Auto "Simple Shoot + Park"** (preselects BWLL). No Pedro. Uses Pinpoint odometry.
  - Shooting: shooter on, wait for speed (0.5–2.5 s), then transfer and intake together for `FEED_TIME_S` = 5 s.
  - Then drives waypoints in robot coordinates (inches; X = forward, Y = left): (21, 0) LEAVE, (21, 29),
    (99, 29), (99, 46) PARK.
  - Safety aborts: odometry not moving, moving away from the target, or heading off by more than 30°.
    Timeout per move scales with distance.
  - Other settings: `SKIP_PARK` (leave only), `HOLD_HEADING`, `START_DELAY_S`, `MAX_POWER` 0.5.
  - INIT telemetry shows Pinpoint status, X/Y and heading for the pod check: push forward -> X up,
    push left -> Y up, turn left -> heading up.
- `PedroAuto.java`: Pedro example auto, `@Disabled` until Pedro is tuned.
- `pedroPathing/Constants.java`: Pedro 2.1.2 setup (motors, Pinpoint, brake in teleop). Mass and velocities are
  **untuned placeholders**.
- `Better.java`: older teleop with Limelight. Not the one in use.

## Turret auto-aim (branch `claude-pablo`, not yet tested on the robot)
- `Turret.java`: class `Field` (start pose, HIVE cell aim points, RED/BLUE by 180 deg rotation) and class `Turret`.
- Robot reference point = drivetrain centre (midway between front and back axles, on the centre line). From the CAD
  (2026-12-02): forward (X) pod 0 mm sideways, strafe (Y) pod 32 mm in front; turret axis 85.6 mm behind.
- Field frame for teleop: same as below (inches, origin audience-left corner). BWLL INIT: D-pad left = RED, right = BLUE,
  then the Pinpoint is set to the start pose. Practice start: back against our alliance wall, facing the HIVE, right side
  touching the FLOWER at (0, 48) (blue: rotated). Teleop INIT always assumes the start spot; there is no auto -> teleop
  pose handoff yet.
- Turret angle 0 = shooter forward at power-on (the encoder counts from there), limits +/-180 deg.
- Turret starts in MANUAL; G2 Y turns auto-aim on. Safety: if it pushes for 0.4 s and the encoder does not follow
  (no movement or wrong way), auto-aim switches off and the Turret line says why (added after the turret spun
  nonstop on the first test, 2026-12-03).
- Gamepad 2: Y auto-aim on/off, D-pad up/down far/audience cell, right stick trim, Back = reset pose on the start spot,
  hold L1 + D-pad up/down = shooter gain tuning.

## New Bot TeleOp aiming (2026-12-14)
- Cell choice is automatic: turret below y = 72 aims at the audience cell, above it at the far cell (3 in margin,
  no switching mid-volley). Gamepad 2 L1 / R1 held = force the left / right cell.
- Flywheel rpm (Eva 2026-12-15): `SHOOTER_RPM` 3420 up to 2.0 m from the cell lip (and without odometry),
  `SHOOTER_RPM_FAR` 4100 beyond 2.0 m, with 5 cm hysteresis. Replaces the model's rpm table.

- Turret moves go through `TurretMotion`: speed and acceleration limits (`TURRET_MAX_SPEED`, `TURRET_MAX_ACCEL`) so the
  gears don't skip, and a +/-188 deg range so it doesn't flip a full turn when the HIVE is straight behind the robot.

- `NewBotRpmTest.java` (TeleOp "New Bot RPM Test"): the match TeleOp with a fixed test rpm (G1 D-pad), G1 X/B/Y marks each of
  the 4 balls IN / SHORT / LONG, one CSV row per volley in /sdcard/FIRST/rpm_tests/, plus a _balls.csv with one row per
  ball (voltage, rpm, flywheel current, kicker used, mark; mark balls in order) and a _trace.csv with every loop
  while the gate is open (rpm, volts, amps, loop time), to find balls the dip detection missed.

- Shot counting (2026-12-15): each ball is its own rpm dip (200 rpm fall from the top, re-arm after 150 rpm climb),
  because in a volley the flywheel never recovers between balls. Once 4 shots are counted the kick is skipped.

## Field geometry used for the auto (BIOBUZZ, from manual figures, +/- 1 in)
Field is 144 x 144 in. Origin is the audience-left corner; x runs toward the blue wall, y away from the audience.
Red alliance wall is x = 0; red side is columns A–C (x < 72).
- HIVE frame base: x 47.3–96.7, y 52.5–91.5. HIVE centers 25.5 in apart: red hive x = 59.25, blue = 84.75.
- Each HIVE is 42.9 in long along y; cells are 12 in deep with openings of 20 x 14 in, tilted 30°, 53.5–65.6 in
  above the tiles.
- At match start, the **red** upward-facing CELL is the audience-side one; it opens toward the audience wall.
  For **blue** it's the far-side one. The field is symmetric under a 180° rotation, so the auto works unchanged
  for both alliances.
- FLOWERS (on the walls): (0, 48), (48, 144), (144, 96), (96, 0).
- Red LOADING ZONE: x 0–11, y 96–119 (against the red wall). Blue: x 133–144, y 24–48.
- Auto start: robot's back against the wall the upward CELL faces, facing the HIVE, with the robot's left side
  2.4 in (6 cm) from the tile seam on its left (red: B/C seam, blue: D/E seam). The robot is then centered on our
  HIVE at about 40 in horizontal distance to the CELL opening.

## Relevant rules (TU10)
- AUTO is 30 s and the 30 s timer must be on (G305). LEAVE (3 pts): the robot no longer touches the perimeter
  wall. AUTO PARK (5 pts): at least partly in our LOADING ZONE. HIVE TIP is 20 pts. SWARM RP: combined
  LEAVE + PARK at or above a threshold, so both alliance robots should leave and park.
- G304 start: fully on our half, touching the wall, not in the LOADING ZONE, not touching a FLOWER,
  exactly 4 POLLEN pre-loads, motionless after INIT.
- G402: no disrupting the opponent in AUTO, and crossing to their half is risky (MAJOR FOUL).
- G403: no powered movement between AUTO and TELEOP. If teleop INIT makes anything twitch, wait for TELEOP to start.
- G417: only launching into the upward CELL may move the HIVE. Launching at a cell while the HIVE is tipping can
  ruin the TIP.

## Open problems / next steps
1. **Field-relative drive behaves exactly like robot-relative**, meaning the heading never changes. The math is
   correct (it's the FTC sample). Likely causes: the Pinpoint isn't mounted flat, or it isn't connected properly
   (I2C cable, port, configured as "goBILDA Pinpoint Odometry Computer" named `DE`). Diagnose by turning the
   robot by hand and watching "Raw heading"; a quarter turn left should read about +90.
2. Test SimpleAuto on the robot: the pod check, the shot from the start position (does 3300 RPM land from about
   40 in?), whether 5 s of feeding is enough, and the waypoint distances.
3. Coordinate with the alliance partner. Our path runs 15–33 in from the alliance wall, and we park in the
   audience half of the LOADING ZONE.
4. Later, with time: tune Pedro (mass, xVelocity/yVelocity, PIDFs), then consider `USE_PEDRO = true` and a
   Pedro auto.
5. After testing on the robot, open a PR from `fix/field-centric-drive` into `Attila`.
