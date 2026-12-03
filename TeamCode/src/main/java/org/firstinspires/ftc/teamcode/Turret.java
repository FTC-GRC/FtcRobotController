package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ReadWriteFile;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.Locale;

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
    /** Upward-facing cell at the start of the match: RED = audience side, BLUE = far side. */
    static boolean startCellIsFar(Alliance a) { return a == Alliance.BLUE; }
}

/**
 * Numbers that describe the turret servo, measured on the robot by the "Turret Calibrate" OpMode and saved in a
 * file on the Control Hub, so nothing has to be typed over. All powers are CRServo powers (-1..1).
 *
 *   neutral       power at which the servo really stands still (its centre is rarely exactly 0)
 *   minPower      extra power (on top of neutral) that the turret needs before it starts to turn (deadband + friction)
 *   degSPerPower  turret speed (deg/s) per unit of power ABOVE minPower
 *   maxPower      extra power above which the turret doesn't get any faster (servo at full speed)
 */
class TurretCalibration {
    static final String FILE_NAME = "turret_calibration.txt";

    double neutral = 0, minPower = 0.10, degSPerPower = 500, maxPower = 0.5;
    boolean fromFile = false;

    static TurretCalibration load() {
        TurretCalibration c = new TurretCalibration();
        try {
            File f = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            if (!f.exists()) return c;
            for (String part : ReadWriteFile.readFile(f).trim().split(";")) {
                String[] kv = part.split("=");
                if (kv.length != 2) continue;
                double v = Double.parseDouble(kv[1].trim());
                switch (kv[0].trim()) {
                    case "neutral":      c.neutral = v; break;
                    case "minPower":     c.minPower = v; break;
                    case "degSPerPower": c.degSPerPower = v; break;
                    case "maxPower":     c.maxPower = v; break;
                }
            }
            c.fromFile = c.degSPerPower > 0 && c.maxPower > c.minPower;
        } catch (Exception e) {
            c = new TurretCalibration();   // unreadable file: defaults, not calibrated
        }
        return c;
    }

    void save() {
        File f = AppUtil.getInstance().getSettingsFile(FILE_NAME);
        ReadWriteFile.writeFile(f, String.format(Locale.US,
                "neutral=%.4f;minPower=%.4f;degSPerPower=%.1f;maxPower=%.4f", neutral, minPower, degSPerPower, maxPower));
        fromFile = true;
    }

    /**
     * The servo power that should make the turret turn at speedDegS (counter-clockwise positive).
     * The inverse of what the calibration measured: below 1 deg/s = stand still.
     */
    double powerFor(double speedDegS) {
        if (Math.abs(speedDegS) < 1.0) return neutral;
        double extra = Math.min(minPower + Math.abs(speedDegS) / degSPerPower, maxPower);
        return neutral + Math.signum(speedDegS) * extra;
    }

    /** Fastest the turret can turn (deg/s). */
    double maxSpeedDegS() { return (maxPower - minPower) * degSPerPower; }

    String describe() {
        return String.format(Locale.US, "%s: neutral %.3f, min %.3f, %.0f deg/s per power, max %.2f (%.0f deg/s)",
                fromFile ? "measured" : "NOT CALIBRATED", neutral, minPower, degSPerPower, maxPower, maxSpeedDegS());
    }
}

/**
 * Turret: SWYFT Torque servo in continuous mode ("PR") turns the 59T turret gear through a 30T gear.
 * A REV Through Bore encoder ("PE", on a motor port) sits on another 30T gear on the same 59T gear.
 *
 * Angles are robot-relative, in degrees, counter-clockwise seen from above:
 *   0 = shooter points forward (intake side), +90 = left, -90 = right, +/-180 = back.
 *
 * WHY IT IS BUILT LIKE THIS (rewritten 2026-12-03 after the turret shook, overshot, and stopped 14 deg short):
 * a continuous servo is not a motor. It ignores small powers (deadband), it can creep at power 0 (its centre is not
 * exactly 0), and with the SDK's default 600-2400 us pulse range it is already at full speed (~270 deg/s on the
 * turret) at about 0.55 power. A PD loop on raw power can't work with that: small errors give a power inside the
 * deadband (stops short), slightly bigger ones give full speed (overshoot, shaking).
 *
 * So the control is in SPEED, not power:
 *   wanted turret speed = AIM_GAIN x error (capped at MAX_SPEED), minus the robot's own turn rate,
 * and TurretCalibration.powerFor() turns that speed into the servo power, using the numbers the "Turret Calibrate"
 * OpMode measured. That's the whole controller: one gain, no ramp, no D term, no learning.
 * Manual mode (D-pad) asks for a fixed speed and HOLDS the angle when the D-pad is released.
 */
class Turret {
    // ---------------- Geometry (measured in the CAD, 2026-12-02) ----------------
    static final double ENCODER_CPR = 8192.0;
    static final double ENCODER_TURNS_PER_TURRET_TURN = 59.0 / 30.0;   // 59T turret gear, 30T encoder gear. CHECK on the robot (test step 2)
    static final double COUNTS_PER_TURRET_DEG = ENCODER_CPR * ENCODER_TURNS_PER_TURRET_TURN / 360.0;   // 44.75
    // Turret axis is 85.6 mm BEHIND the drivetrain centre, on the centre line (CAD: axis y 77.63, centre y -8.0,
    // midway between the front and back axles). The Pinpoint pod offsets are measured from the same centre.
    static final double TURRET_OFFSET_FORWARD_IN = -85.6 / 25.4;
    static final double TURRET_OFFSET_LEFT_IN    = 0.0;

    // ---------------- Set on the robot ----------------
    // Where the shooter points when INIT is pressed. The encoder counts from there, so the turret MUST point
    // straight forward at every INIT (put a mark on the robot and on the turret).
    static final double START_ANGLE_DEG = 0.0;
    // Cable limits: the turret never goes outside these (robot-relative, degrees).
    static final double MIN_ANGLE_DEG = -180.0;
    static final double MAX_ANGLE_DEG =  180.0;
    // Directions (test step 1 in "Turret Calibrate"): D-pad LEFT must turn the turret LEFT (counter-clockwise seen
    // from above) AND make the angle go UP.
    //   turret turns RIGHT on D-pad left  -> flip SERVO_DIRECTION
    //   turret turns left but the angle goes DOWN -> flip ENCODER_SIGN
    static final DcMotorSimple.Direction SERVO_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final double ENCODER_SIGN = -1.0;

    // ---------------- Control ----------------
    static final double AIM_GAIN_START = 5.0;      // deg/s of turret speed per deg of error (10 deg off -> 50 deg/s)
    static final double MAX_SPEED_DEG_S = 180.0;   // auto-aim speed cap (the servo can do ~270 on the turret)
    static final double MANUAL_SPEED_DEG_S = 90.0; // D-pad speed
    static final double ON_TARGET_DEG = 1.0;       // inside this: stop correcting...
    static final double RESTART_DEG = 2.5;         // ...until the error is bigger than this again (no buzzing around 0)
    // Stiction help: if the turret should move but doesn't, add power slowly until it does.
    static final double STUCK_SPEED_DEG_S = 5.0;
    static final double BOOST_RATE_PER_S = 0.3;
    static final double MAX_BOOST = 0.15;
    static final double TRIM_RATE_DEG_S = 20.0;    // stick fully over = 20 deg/s of trim
    static final double MAX_TRIM_DEG = 15.0;
    static final double UNCALIBRATED_MANUAL_POWER = 0.3;
    // Safety: if it asks for a real speed for CHECK_TIME_S and the encoder doesn't follow (no movement, or the
    // wrong way), the turret stops and the Turret line says why.
    static final double CHECK_TIME_S = 0.5;
    static final double CHECK_MIN_SPEED_DEG_S = 30.0;
    static final double CHECK_MIN_MOVE_DEG = 2.0;

    private final CRServo servo;
    private final DcMotorEx encoder;
    private final TurretCalibration cal;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime checkTimer = new ElapsedTime();

    private boolean autoAim = false;   // starts in MANUAL: driver 2 presses Y to turn auto-aim on
    private boolean targetFar;
    private double trimDeg = 0;
    private double aimGain = AIM_GAIN_START;
    private boolean lastToggle = false, lastFar = false, lastAudience = false, lastGainUp = false, lastGainDown = false;

    private boolean holding = false, onTarget = false;
    private double holdDeg = START_ANGLE_DEG;
    private double boost = 0;
    private String fault = "";
    private double checkStartAngle = 0, checkSpeedSum = 0;
    private int checkSamples = 0;

    // For telemetry
    private int rawCounts = 0;
    private double angleDeg = START_ANGLE_DEG, speedDegS = 0, wantSpeedDegS = 0, aimDeg = 0, targetDeg = 0;
    private double errDeg = 0, power = 0, distanceIn = 0, loopMs = 0;
    private boolean clamped = false;
    private String status = "";

    Turret(HardwareMap hardwareMap, Field.Alliance alliance) {
        servo   = hardwareMap.get(CRServo.class, "PR");
        encoder = hardwareMap.get(DcMotorEx.class, "PE");
        servo.setDirection(SERVO_DIRECTION);
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);   // turret must point straight forward now
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        cal = TurretCalibration.load();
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
        if (c.autoAimToggle && !lastToggle) {
            autoAim = !autoAim && cal.fromFile;   // auto-aim only with a measured servo
            fault = ""; holding = false; onTarget = false; boost = 0; resetCheck();
        }
        if (c.cellFar && !lastFar)           targetFar = true;
        if (c.cellAudience && !lastAudience) targetFar = false;
        if (c.kpUp && !lastGainUp)           aimGain = Math.min(aimGain * 1.25, 15.0);
        if (c.kpDown && !lastGainDown)       aimGain = Math.max(aimGain * 0.8, 1.0);
        lastToggle = c.autoAimToggle; lastFar = c.cellFar; lastAudience = c.cellAudience;
        lastGainUp = c.kpUp; lastGainDown = c.kpDown;
        trimDeg = Range.clip(trimDeg - c.trim * TRIM_RATE_DEG_S * dt, -MAX_TRIM_DEG, MAX_TRIM_DEG);   // stick right = aim right
        if (c.trimReset) trimDeg = 0;

        // ---- Sensors ----
        rawCounts = encoder.getCurrentPosition();
        angleDeg  = START_ANGLE_DEG + ENCODER_SIGN * rawCounts / COUNTS_PER_TURRET_DEG;
        speedDegS = ENCODER_SIGN * encoder.getVelocity() / COUNTS_PER_TURRET_DEG;   // measured by the hub itself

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

        // ---- What speed do we want? ----
        boolean closedLoop;   // true when we steer to an angle (then the stiction boost and the safety check apply)
        if (!cal.fromFile) {
            // No calibration: plain manual power only, so the turret can still be pointed for a match.
            status = "NOT CALIBRATED: run the Turret Calibrate OpMode. Manual only";
            power = c.turretLeft ? UNCALIBRATED_MANUAL_POWER : c.turretRight ? -UNCALIBRATED_MANUAL_POWER : 0;
            power = applyLimits(power);
            servo.setPower(power);
            wantSpeedDegS = 0;
            return;
        } else if (!autoAim && (c.turretLeft || c.turretRight)) {
            wantSpeedDegS = c.turretLeft ? MANUAL_SPEED_DEG_S : -MANUAL_SPEED_DEG_S;
            holding = false;
            closedLoop = false;
            targetDeg = angleDeg;
            status = "MANUAL: turning";
        } else if (!autoAim) {
            if (!holding) { holdDeg = angleDeg; holding = true; onTarget = false; }
            targetDeg = holdDeg;
            wantSpeedDegS = speedToward(holdDeg, 0);
            closedLoop = true;
            status = fault.isEmpty() ? "MANUAL: holding (D-pad left/right to turn)" : "STOPPED: " + fault;
            if (!fault.isEmpty()) { wantSpeedDegS = 0; closedLoop = false; }
        } else if (!poseOk) {
            wantSpeedDegS = 0;
            closedLoop = false;
            status = "AUTO: no odometry, holding";
        } else {
            // Robot turns left -> the target moves right relative to the robot -> turret turns right at the same rate.
            wantSpeedDegS = speedToward(targetDeg, -headingVelDegS);
            closedLoop = true;
            status = clamped ? "AUTO: target past cable limit" : (onTarget ? "AUTO: ON TARGET" : "AUTO: turning");
        }
        errDeg = targetDeg - angleDeg;

        // ---- Stiction help: should move, doesn't -> push a bit harder, slowly ----
        boolean shouldMove = closedLoop && !onTarget && Math.abs(wantSpeedDegS) > 1.0;
        if (shouldMove && Math.abs(speedDegS) < STUCK_SPEED_DEG_S) boost = Math.min(boost + BOOST_RATE_PER_S * dt, MAX_BOOST);
        else if (!shouldMove || Math.abs(speedDegS) > 3 * STUCK_SPEED_DEG_S) boost = 0;

        power = cal.powerFor(wantSpeedDegS);
        if (Math.abs(wantSpeedDegS) >= 1.0) power += Math.signum(wantSpeedDegS) * boost;
        power = applyLimits(Range.clip(power, -1, 1));
        servo.setPower(power);

        if (closedLoop) checkRunaway(); else resetCheck();
    }

    /** Speed (deg/s) that brings the turret to goalDeg: proportional to the error, capped; plus a feedforward. */
    private double speedToward(double goalDeg, double feedforwardDegS) {
        double err = goalDeg - angleDeg;
        if (Math.abs(err) <= ON_TARGET_DEG) onTarget = true;
        else if (Math.abs(err) > RESTART_DEG) onTarget = false;
        double p = onTarget ? 0 : Range.clip(aimGain * err, -MAX_SPEED_DEG_S, MAX_SPEED_DEG_S);
        return Range.clip(p + feedforwardDegS, -MAX_SPEED_DEG_S, MAX_SPEED_DEG_S);
    }

    /** Never drive further into a cable limit. Power is compared with neutral, because that's where it stands still. */
    private double applyLimits(double p) {
        double push = p - cal.neutral;
        if (angleDeg >= MAX_ANGLE_DEG && push > 0) { status += " | at LEFT cable limit"; return cal.neutral; }
        if (angleDeg <= MIN_ANGLE_DEG && push < 0) { status += " | at RIGHT cable limit"; return cal.neutral; }
        return p;
    }

    /**
     * Every CHECK_TIME_S: if we clearly asked for speed one way, the encoder must have moved at least
     * CHECK_MIN_MOVE_DEG that way. If not, stop everything (wrong sign, encoder unplugged, turret jammed).
     */
    private void checkRunaway() {
        checkSpeedSum += wantSpeedDegS;
        checkSamples++;
        if (checkTimer.seconds() < CHECK_TIME_S) return;
        double avgWant = checkSpeedSum / checkSamples;
        double moved = angleDeg - checkStartAngle;
        if (Math.abs(avgWant) >= CHECK_MIN_SPEED_DEG_S) {
            if (Math.abs(moved) < CHECK_MIN_MOVE_DEG) fault = "encoder PE not counting, or turret stuck";
            else if (Math.signum(moved) != Math.signum(avgWant)) fault = "turning the wrong way: run Turret Calibrate step 1";
            if (!fault.isEmpty()) { autoAim = false; holding = true; servo.setPower(cal.neutral); power = cal.neutral; }
        }
        resetCheck();
    }

    private void resetCheck() {
        checkTimer.reset();
        checkStartAngle = angleDeg;
        checkSpeedSum = 0;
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

    void stop() { servo.setPower(cal.neutral); }

    boolean isAutoAim()      { return autoAim; }
    boolean isTargetFar()    { return targetFar; }
    double getAngleDeg()     { return angleDeg; }
    int getRawCounts()       { return rawCounts; }
    double getAimDeg()       { return aimDeg; }
    double getTargetDeg()    { return targetDeg; }
    double getTrimDeg()      { return trimDeg; }
    double getPower()        { return power; }
    double getErrDeg()       { return errDeg; }
    double getSpeedDegS()    { return speedDegS; }
    double getWantSpeedDegS(){ return wantSpeedDegS; }
    double getAimGain()      { return aimGain; }
    double getBoost()        { return boost; }
    double getLoopMs()       { return loopMs; }
    double getDistanceIn()   { return distanceIn; }
    String getStatus()       { return status; }
    String getCalibration()  { return cal.describe(); }
}
