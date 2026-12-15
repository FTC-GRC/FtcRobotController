package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Field positions for BIOBUZZ, in INCHES, in the same field frame as the repo CLAUDE.md:
 *   origin = audience-left corner, +x toward the BLUE wall, +y away from the audience.
 *   Heading 0 = robot faces +x, counter-clockwise (turning left) is positive.
 * The field is symmetric under a 180 deg rotation about its centre (72, 72), so every BLUE
 * position is the RED one rotated: (x, y, h) -> (144 - x, 144 - y, h + 180).
 */
class Field {
    enum Alliance { RED, BLUE }

    static final double SIZE_IN = 144.0;

    // ---------------- HIVE CELL targets (aim points, from the manual figures, +/- 1 in) ----------------
    // RED HIVE centre x = 59.25. Each HIVE is 42.9 in long (y 50.55..93.45), cells are 12 in deep at
    // both ends, so the cell centres are 6 in in from each end. Opening is 53.5-65.6 in up; only x/y
    // matter for turning the turret.
    static final double RED_HIVE_X       = 59.25;
    static final double CELL_AUDIENCE_Y  = 72.0 - (42.9 / 2 - 6.0);   // 56.55
    static final double CELL_FAR_Y       = 72.0 + (42.9 / 2 - 6.0);   // 87.45

    // ---------------- START POSE (RED). TODO: confirm with the team ----------------
    // Eva's start spot: robot against the RED alliance wall (x = 0), right next to (above, in the
    // manual's top-down figure) the FLOWER on that wall at y = 48.
    // These are the coordinates of the robot's Pinpoint tracking centre (the middle of the
    // drivetrain, see Turret.TURRET_OFFSET_FORWARD_IN).
    // ASSUMED until the team confirms: back of the robot against the wall, robot facing the HIVE (+x),
    // robot's right side touching the FLOWER.
    static final double ROBOT_BACK_TO_CENTRE_IN = 188.5 / 25.4;   // CAD: back C-channel y 180.5, drivetrain centre y -8.0 -> 7.42 in
    static final double ROBOT_SIDE_TO_CENTRE_IN = 223.0 / 25.4;   // CAD: 446 mm over the plywood -> 8.78 in
    static final double FLOWER_HALF_WIDTH_IN    = 4.0;            // TODO measure: FLOWER centre to the edge the robot touches
    static final double RED_START_X  = ROBOT_BACK_TO_CENTRE_IN;
    static final double RED_START_Y  = 48.0 + FLOWER_HALF_WIDTH_IN + ROBOT_SIDE_TO_CENTRE_IN;
    static final double RED_START_HEADING_DEG = 0;               // facing +x (toward the HIVEs)

    /** Heading the driver looks along from their ALLIANCE AREA (used for field-relative driving). */
    static double driverHeadingDeg(Alliance a) { return a == Alliance.RED ? 0 : 180; }

    static double startX(Alliance a)          { return a == Alliance.RED ? RED_START_X : SIZE_IN - RED_START_X; }
    static double startY(Alliance a)          { return a == Alliance.RED ? RED_START_Y : SIZE_IN - RED_START_Y; }
    static double startHeadingDeg(Alliance a) { return a == Alliance.RED ? RED_START_HEADING_DEG : RED_START_HEADING_DEG + 180; }

    /** Our HIVE's cell. far = the cell away from the audience (for RED; rotated for BLUE). */
    static double cellX(Alliance a)               { return a == Alliance.RED ? RED_HIVE_X : SIZE_IN - RED_HIVE_X; }
    static double cellY(Alliance a, boolean far) {
        // For BLUE the 180 deg rotation swaps which end is "far": we keep far = away from the audience
        // in FIELD terms, so the driver's choice means the same physical end on both alliances.
        return far ? CELL_FAR_Y : CELL_AUDIENCE_Y;
    }
    /** Middle of the cell's bottom lip, on the outer end of the HIVE. The shooter rpm table counts distance from here. */
    static double cellLipY(boolean far) { return far ? 72.0 + 42.9 / 2 : 72.0 - 42.9 / 2; }   // 93.45 / 50.55
    /** Upward-facing cell at the start of the match: RED = audience side, BLUE = far side. */
    static boolean startCellIsFar(Alliance a) { return a == Alliance.BLUE; }
}

/**
 * Turret: Swyft servo in continuous mode ("PR") turns the 59T turret gear through a 30T gear.
 * A REV Through Bore encoder ("PE", on a motor port) sits on another 30T gear on the same 59T gear.
 *
 * Angles are robot-relative, in degrees, counter-clockwise seen from above:
 *   0 = shooter points forward (intake side), +90 = left, -90 = right, +/-180 = back.
 *
 * Auto-aim: aimDeg = atan2(target - turret position) - robot heading + trim, then a PD loop
 * plus a feedforward that counter-rotates the turret while the robot turns.
 */
class Turret {
    // ---------------- Geometry (measured in the CAD, 2026-12-02) ----------------
    static final double ENCODER_CPR = 8192.0;
    static final double ENCODER_TURNS_PER_TURRET_TURN = 59.0 / 30.0;   // 59T turret gear, 30T encoder gear (was 2.0)
    static final double COUNTS_PER_TURRET_DEG = ENCODER_CPR * ENCODER_TURNS_PER_TURRET_TURN / 360.0;
    // Turret axis is 85.6 mm BEHIND the drivetrain centre, on the centre line (CAD: axis y 77.63, centre y -8.0,
    // midway between the front and back axles). The Pinpoint pod offsets are measured from the same centre.
    static final double TURRET_OFFSET_FORWARD_IN = -85.6 / 25.4;
    static final double TURRET_OFFSET_LEFT_IN    = 0.0;

    // ---------------- Set on the robot ----------------
    // Where the shooter points when the robot is switched on / INIT is pressed. The encoder only
    // counts from there, so the turret MUST start in this position every time (mark it!).
    static final double START_ANGLE_DEG = 0.0;             // TODO confirm with the team
    // Cable limits: the turret never goes outside these (robot-relative, degrees).
    static final double MIN_ANGLE_DEG = -180.0;            // TODO confirm with the team
    static final double MAX_ANGLE_DEG =  180.0;
    // Direction check (see the test steps in the telemetry / README):
    //   hold gamepad D-pad LEFT in manual mode -> turret must turn LEFT (counter-clockwise from above),
    //   and "Turret angle" must go UP.
    static final DcMotorSimple.Direction SERVO_DIRECTION = DcMotorSimple.Direction.REVERSE;   // flip if it turns right
    static final double ENCODER_SIGN = -1.0;   // robot test 2026-12-03: turning LEFT made the raw count go DOWN

    // ---------------- Control (tune on the robot) ----------------
    // 2026-12-03: KP 0.015 / KS 0.05 / tolerance 1 deg made the turret shake hard on the robot.
    // KP can be changed live: gamepad 2 hold L1 + D-pad right (x1.25) / left (x0.8). Write the good value here.
    static final double KP_START = 0.006;    // power per degree of error
    // Video 2 (2026-12-03): standing still it swung +/-25 deg at ~200 deg/s -> much more braking needed.
    static final double KD_PER_KP = 0.25;    // KD = KP * this (braking, on the measured turret speed)
    static final double KS = 0.03;           // small push to get past the servo's deadband
    static final double TOLERANCE_DEG = 2.0; // once inside this: on target, stop pushing (stops the shaking)
    static final double RESTART_DEG = 4.0;   // ...and only start correcting again past this (hysteresis)
    // Robot-turn feedforward: the turret counter-turns at the robot's turn rate. Needs the turret's speed per unit
    // power, which the code measures itself while D-pad left/right is held in MANUAL (start value = a guess).
    // Video 1: ~60 deg/s per power, video 2: ~400. Not linear; the "Turret Test" OpMode measures the real curve.
    static final double START_DEG_S_PER_POWER = 250.0;
    static final double MAX_POWER = 0.6;     // auto-aim power limit (video 2: power 0.85 already gave ~345 deg/s)
    static final double MAX_FF_POWER = 0.4;  // cap on the robot-turn feedforward
    static final double SOFT_LIMIT_DEG = 40; // slow down over the last 40 deg before a cable limit (it overshot to 195)
    static final double MAX_POWER_CHANGE_PER_S = 4.0;   // power ramp: 0 -> 0.6 in 0.15 s, no sudden flips
    static final double SPEED_FILTER = 0.3;  // 0..1, smoothing of the measured turret speed
    static final double MANUAL_POWER = 0.7;
    static final double TRIM_RATE_DEG_S = 20.0;   // stick fully over = 20 deg/s of trim
    static final double MAX_TRIM_DEG = 15.0;
    // Safety: in auto-aim, if the turret is pushed for CHECK_TIME_S and the encoder doesn't follow
    // (no movement, or movement the wrong way), auto-aim switches itself off.
    static final double CHECK_TIME_S = 0.6;
    static final double CHECK_MIN_POWER = 0.25;   // only judge while it is really pushing (low power may not move the servo)
    static final double CHECK_MIN_MOVE_DEG = 1.0;

    private final CRServo servo;
    private final DcMotor encoder;
    private final ElapsedTime timer = new ElapsedTime();

    private boolean autoAim = false;   // starts in MANUAL: driver 2 presses Y to turn auto-aim on
    private String fault = "";
    private int rawCounts = 0;
    private final ElapsedTime checkTimer = new ElapsedTime();
    private double checkStartAngle = 0, checkPowerSum = 0;
    private int checkSamples = 0;
    private boolean lastToggle = false, lastFar = false, lastAudience = false;
    private boolean targetFar;
    private double trimDeg = 0;
    private double kp = KP_START;
    private boolean lastKpUp = false, lastKpDown = false;
    private double lastAngle = 0, speedDegS = 0;
    private double degSPerPower = START_DEG_S_PER_POWER;
    private boolean learned = false, onTarget = false;
    private double errDeg = 0, loopMs = 0;
    private final ElapsedTime manualHold = new ElapsedTime();
    private boolean haveLastErr = false;

    // For telemetry
    private double angleDeg = START_ANGLE_DEG, aimDeg = 0, targetDeg = 0, power = 0, distanceIn = 0;
    private boolean clamped = false;
    private String status = "";

    Turret(HardwareMap hardwareMap, Field.Alliance alliance) {
        servo   = hardwareMap.get(CRServo.class, "PR");
        encoder = hardwareMap.get(DcMotor.class, "PE");
        servo.setDirection(SERVO_DIRECTION);
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);   // turret must be at START_ANGLE_DEG now
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        targetFar = Field.startCellIsFar(alliance);
    }

    void setAlliance(Field.Alliance alliance) { targetFar = Field.startCellIsFar(alliance); }

    /**
     * @param xIn, yIn, headingRad  robot pose on the field (Pinpoint tracking centre)
     * @param headingVelDegS        robot turn rate, counter-clockwise positive
     * @param poseOk                false if the Pinpoint isn't READY: then auto-aim holds still
     */
    void update(Control c, Field.Alliance alliance, double xIn, double yIn, double headingRad,
                double headingVelDegS, boolean poseOk) {
        loopMs = timer.milliseconds();
        double dt = Range.clip(timer.seconds(), 1e-3, 0.1);
        timer.reset();

        // ---- Buttons ----
        if (c.autoAimToggle && !lastToggle) { autoAim = !autoAim; haveLastErr = false; fault = ""; resetCheck(); }
        if (c.cellFar && !lastFar)           targetFar = true;
        if (c.cellAudience && !lastAudience) targetFar = false;
        lastToggle = c.autoAimToggle; lastFar = c.cellFar; lastAudience = c.cellAudience;
        trimDeg = Range.clip(trimDeg - c.trim * TRIM_RATE_DEG_S * dt, -MAX_TRIM_DEG, MAX_TRIM_DEG);   // stick right = aim right
        if (c.trimReset) trimDeg = 0;

        if (c.kpUp && !lastKpUp)     kp = Math.min(kp * 1.25, 0.05);
        if (c.kpDown && !lastKpDown) kp = Math.max(kp * 0.8, 0.001);
        lastKpUp = c.kpUp; lastKpDown = c.kpDown;

        rawCounts = encoder.getCurrentPosition();
        angleDeg = START_ANGLE_DEG + ENCODER_SIGN * rawCounts / COUNTS_PER_TURRET_DEG;
        double rawSpeed = haveLastErr ? (angleDeg - lastAngle) / dt : 0;
        speedDegS += SPEED_FILTER * (rawSpeed - speedDegS);
        lastAngle = angleDeg;
        haveLastErr = true;

        // ---- Aim math (always computed, so it can be checked on telemetry with auto-aim off) ----
        double cos = Math.cos(headingRad), sin = Math.sin(headingRad);
        double turretX = xIn + TURRET_OFFSET_FORWARD_IN * cos - TURRET_OFFSET_LEFT_IN * sin;
        double turretY = yIn + TURRET_OFFSET_FORWARD_IN * sin + TURRET_OFFSET_LEFT_IN * cos;
        double dx = Field.cellX(alliance) - turretX;
        double dy = Field.cellY(alliance, targetFar) - turretY;
        distanceIn = Math.hypot(dx, dy);
        aimDeg = wrapDeg(Math.toDegrees(Math.atan2(dy, dx) - headingRad) + trimDeg);
        targetDeg = chooseWithinLimits(aimDeg, angleDeg);
        clamped = Math.abs(wrapDeg(targetDeg - aimDeg)) > 0.5;

        // ---- Output ----
        if (!autoAim) {
            status = fault.isEmpty() ? "MANUAL (D-pad left/right)" : "STOPPED: " + fault;
            power = c.turretLeft ? MANUAL_POWER : c.turretRight ? -MANUAL_POWER : 0;
            // Learn the turret speed per unit power while a D-pad is held steadily (after 0.3 s spin-up).
            if (power == 0 || Math.abs(angleDeg) > 170) manualHold.reset();
            else if (manualHold.seconds() > 0.3 && Math.signum(speedDegS) == Math.signum(power)) {
                double g = Math.abs(speedDegS / power);
                degSPerPower = learned ? degSPerPower + 0.1 * (g - degSPerPower) : g;
                learned = true;
            }
            onTarget = false;
        } else if (!poseOk) {
            status = "AUTO: no odometry, holding";
            power = 0;
        } else {
            double err = targetDeg - angleDeg;
            errDeg = err;
            // robot turns left -> turret turns right at the same rate to stay on target
            double ff = Range.clip(-headingVelDegS / Math.max(degSPerPower, 30.0), -MAX_FF_POWER, MAX_FF_POWER);
            // Video 2026-12-03: after the target jumped to the other side of the cable limit (error -150 deg), the
            // feedforward kept pushing the old way (power +0.12). Far from the target, only use it when it helps.
            if (Math.abs(err) > 20 && Math.signum(ff) != Math.signum(err)) ff = 0;
            if (Math.abs(err) <= TOLERANCE_DEG) onTarget = true;
            else if (Math.abs(err) > RESTART_DEG) onTarget = false;
            double want;
            if (onTarget) {
                want = Math.abs(headingVelDegS) > 5 ? ff : 0;   // still: no tiny corrections; turning: follow the robot
            } else {
                want = kp * err - kp * KD_PER_KP * speedDegS + ff + Math.signum(err) * KS;
            }
            want = Range.clip(want, -MAX_POWER, MAX_POWER);
            double step = MAX_POWER_CHANGE_PER_S * dt;
            power = Range.clip(want, power - step, power + step);
            status = clamped ? "AUTO: target past cable limit" :  (onTarget ? "AUTO: ON TARGET" : "AUTO: turning");
            checkRunaway();
        }
        // Cable limits, also in manual mode: slow down near them, stop at them
        if (autoAim && power > 0 && angleDeg > MAX_ANGLE_DEG - SOFT_LIMIT_DEG)
            power *= Range.clip((MAX_ANGLE_DEG - angleDeg) / SOFT_LIMIT_DEG, 0, 1);
        if (autoAim && power < 0 && angleDeg < MIN_ANGLE_DEG + SOFT_LIMIT_DEG)
            power *= Range.clip((angleDeg - MIN_ANGLE_DEG) / SOFT_LIMIT_DEG, 0, 1);
        if (angleDeg >= MAX_ANGLE_DEG && power > 0) { power = 0; status += " | blocked: at LEFT cable limit"; }
        if (angleDeg <= MIN_ANGLE_DEG && power < 0) { power = 0; status += " | blocked: at RIGHT cable limit"; }
        servo.setPower(power);
    }

    double getErrDeg()       { return errDeg; }
    double getSpeedDegS()    { return speedDegS; }
    double getDegSPerPower() { return degSPerPower; }
    boolean isLearned()      { return learned; }
    double getLoopMs()       { return loopMs; }

    /**
     * Every CHECK_TIME_S: if the average power was clearly pushing one way, the encoder must have moved
     * at least CHECK_MIN_MOVE_DEG the same way. If not, stop and switch auto-aim off.
     */
    private void checkRunaway() {
        checkPowerSum += power;
        checkSamples++;
        if (checkTimer.seconds() < CHECK_TIME_S) return;
        double avgPower = checkPowerSum / checkSamples;
        double moved = angleDeg - checkStartAngle;
        if (Math.abs(avgPower) >= CHECK_MIN_POWER) {
            if (Math.abs(moved) < CHECK_MIN_MOVE_DEG) {
                fault = "encoder PE not counting (or turret stuck)";
            } else if (Math.signum(moved) != Math.signum(avgPower)) {
                fault = "turning the wrong way: flip ENCODER_SIGN";
            }
            if (!fault.isEmpty()) { autoAim = false; power = 0; }
        }
        resetCheck();
    }

    private void resetCheck() {
        checkTimer.reset();
        checkStartAngle = angleDeg;
        checkPowerSum = 0;
        checkSamples = 0;
    }

    /** Of all the ways to reach aimDeg (aim, aim +/- 360, ...), the one inside the cable limits closest to now. */
    static double chooseWithinLimits(double aimDeg, double currentDeg) {
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double candidate = aimDeg + 360.0 * k;
            if (candidate < MIN_ANGLE_DEG || candidate > MAX_ANGLE_DEG) continue;
            if (Double.isNaN(best) || Math.abs(candidate - currentDeg) < Math.abs(best - currentDeg)) best = candidate;
        }
        if (!Double.isNaN(best)) return best;
        // Not reachable: stop at whichever limit is closer to the aim (by angle).
        return Math.abs(wrapDeg(aimDeg - MIN_ANGLE_DEG)) < Math.abs(wrapDeg(aimDeg - MAX_ANGLE_DEG)) ? MIN_ANGLE_DEG : MAX_ANGLE_DEG;
    }

    static double wrapDeg(double deg) {
        deg = deg % 360.0;
        if (deg > 180) deg -= 360;
        if (deg <= -180) deg += 360;
        return deg;
    }

    void stop() { servo.setPower(0); }

    boolean isAutoAim()    { return autoAim; }
    boolean isTargetFar()  { return targetFar; }
    double getAngleDeg()   { return angleDeg; }
    int getRawCounts()     { return rawCounts; }
    double getAimDeg()     { return aimDeg; }
    double getTargetDeg()  { return targetDeg; }
    double getTrimDeg()    { return trimDeg; }
    double getPower()      { return power; }
    double getKp()         { return kp; }
    double getDistanceIn() { return distanceIn; }
    String getStatus()     { return status; }
}
