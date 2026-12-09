package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * New-robot turret: a Swyft servo in POSITION mode ("PR"), programmed to 320 deg, 500-2500 us.
 * Gears: REV 60T on the servo -> REV 30T, printed 35T -> 59T turret gear. Turret = servo x 70/59, range +/-189.8 deg.
 *   servo position = FORWARD_POS + turretDeg / 379.7   (FORWARD_POS = where the shooter points straight forward)
 * No encoder: the servo goes where we tell it. We don't know WHEN it gets there, so the code estimates that from
 * TURRET_DEG_PER_S. Shooting waits for that estimate ("ready").
 *
 * Switching to the Swyft Speed servo later: program it to 320 deg too, then measure and change TURRET_DEG_PER_S
 * (and DEG_PER_SERVO_RANGE if it's programmed to another range). Nothing else changes.
 *
 * Angles: robot-relative, degrees, counter-clockwise from above. 0 = forward (intake side), +90 = left.
 */
class TurretServo {
    // ---------------- Hardware ----------------
    static final double SERVO_RANGE_DEG = 320.0;                                 // as programmed in the Swyft programmer
    static final double DEG_PER_SERVO_RANGE = SERVO_RANGE_DEG * 70.0 / 59.0;    // 379.7 turret deg for servo 0..1
    static final Servo.Direction DIRECTION = TuningValues.TURRET_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD;
    // Servo position where the shooter points straight forward. Mesh the gears with PR at 0.5 and the shooter
    // forward; whatever is left over (less than one tooth) you find with the Servo Tuner and put here.
    static final double FORWARD_POS = TuningValues.TURRET_FORWARD_POS;
    static final double MIN_DEG = TuningValues.TURRET_MIN_DEG, MAX_DEG = TuningValues.TURRET_MAX_DEG;  // cable limits (mechanical +/-189.8)

    // ---------------- Timing (MEASURE on the robot: time a 0 -> 180 deg move in the Servo Tuner) ----------------
    static final double TURRET_DEG_PER_S = TuningValues.TURRET_DEG_PER_S;
    static final double SETTLE_S = TuningValues.TURRET_SETTLE_S;   // extra wait after the estimate says "arrived"
    static final double AIM_TOL_DEG = 2.0;          // to shoot: command within this of the aim (not stuck at a limit)

    // ---------------- Driver ----------------
    static final double MANUAL_DEG_S = 120.0;
    static final double TRIM_RATE_DEG_S = 20.0;
    static final double MAX_TRIM_DEG = 15.0;

    // ---------------- Geometry ----------------
    // Turret axis behind the drivetrain centre (Pinpoint reference point, CAD y -8.0), on the centre line.
    // CAD plan 2026-12-05: turret moved 20 mm forward (Top Plate d28 107.2, axis y 46.55) -> 54.55 mm behind.
    // If the turret is still at d28 87.2 (axis y 66.55), use 74.55.
    static final double TURRET_OFFSET_FORWARD_IN = -54.55 / 25.4;
    static final double TURRET_OFFSET_LEFT_IN = 0.0;

    private final ServoImplEx servo;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private boolean started = false, autoAim = true, targetFar;
    private boolean lastToggle = false, lastFar = false, lastAudience = false, arrived = false;
    private double cmdDeg = 0, estDeg = 0, aimDeg = 0, trimDeg = 0, distanceIn = 0;
    private boolean clamped = false;
    private String status = "not started";

    TurretServo(HardwareMap hw, Field.Alliance alliance) {
        servo = hw.get(ServoImplEx.class, "PR");
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        servo.setDirection(DIRECTION);
        targetFar = Field.startCellIsFar(alliance);
        // No position in INIT: nothing may move then. start() sends the first position.
    }

    void setAlliance(Field.Alliance alliance) { targetFar = Field.startCellIsFar(alliance); }

    /** Turret is assumed to point forward (0 deg) at start: the servo was there when powered off. */
    void start() {
        cmdDeg = 0;
        estDeg = 0;
        servo.setPosition(toPosition(cmdDeg));
        started = true;
        timer.reset();
    }

    static double toPosition(double turretDeg) { return Range.clip(FORWARD_POS + turretDeg / DEG_PER_SERVO_RANGE, 0, 1); }

    /**
     * @param autoAimToggle, cellFar, cellAudience  buttons (edge-detected here)
     * @param manual  -1 / 0 / +1: turn right / hold / turn left (manual mode only)
     * @param trimStick  -1..1, stick right = aim more to the right
     */
    void update(boolean autoAimToggle, boolean cellFar, boolean cellAudience, double manual, double trimStick,
                boolean trimReset, Field.Alliance alliance, double xIn, double yIn, double headingRad, boolean poseOk) {
        double dt = Range.clip(timer.seconds(), 1e-3, 0.1);
        timer.reset();

        if (autoAimToggle && !lastToggle) autoAim = !autoAim;
        if (cellFar && !lastFar) targetFar = true;
        if (cellAudience && !lastAudience) targetFar = false;
        lastToggle = autoAimToggle; lastFar = cellFar; lastAudience = cellAudience;
        trimDeg = Range.clip(trimDeg - trimStick * TRIM_RATE_DEG_S * dt, -MAX_TRIM_DEG, MAX_TRIM_DEG);
        if (trimReset) trimDeg = 0;

        // Aim (always computed, so it can be checked on telemetry in manual mode)
        double cos = Math.cos(headingRad), sin = Math.sin(headingRad);
        double tx = xIn + TURRET_OFFSET_FORWARD_IN * cos - TURRET_OFFSET_LEFT_IN * sin;
        double ty = yIn + TURRET_OFFSET_FORWARD_IN * sin + TURRET_OFFSET_LEFT_IN * cos;
        double dx = Field.cellX(alliance) - tx;
        double dy = Field.cellY(alliance, targetFar) - ty;
        distanceIn = Math.hypot(dx, dy);
        aimDeg = wrapDeg(Math.toDegrees(Math.atan2(dy, dx) - headingRad) + trimDeg);

        double before = cmdDeg;
        if (autoAim && poseOk) {
            cmdDeg = chooseWithinLimits(aimDeg, cmdDeg);
            clamped = Math.abs(wrapDeg(cmdDeg - aimDeg)) > AIM_TOL_DEG;
            status = clamped ? "AUTO: aim is past the cable limit" : "AUTO";
        } else {
            cmdDeg = Range.clip(cmdDeg + manual * MANUAL_DEG_S * dt, MIN_DEG, MAX_DEG);
            clamped = false;
            status = autoAim ? "AUTO: no odometry, holding" : "MANUAL (D-pad left/right)";
        }
        if (!started) return;
        servo.setPosition(toPosition(cmdDeg));

        // Where is the turret really? Move the estimate toward the command at the measured speed.
        double step = TURRET_DEG_PER_S * dt;
        estDeg += Range.clip(cmdDeg - estDeg, -step, step);
        boolean atCmd = Math.abs(cmdDeg - estDeg) < 0.5;
        if (atCmd && !arrived) settleTimer.reset();
        arrived = atCmd;
        if (Math.abs(cmdDeg - before) > 0.5) settleTimer.reset();   // a real new target restarts the settle wait
    }

    /** Ready to shoot: turret has (by estimate) arrived and settled, and in auto it points at the target. */
    boolean isReady() {
        if (!started || !arrived || settleTimer.seconds() < SETTLE_S) return false;
        return !autoAim || !clamped;
    }

    static double chooseWithinLimits(double aim, double current) {
        double best = Double.NaN;
        for (int k = -1; k <= 1; k++) {
            double c = aim + 360.0 * k;
            if (c < MIN_DEG || c > MAX_DEG) continue;
            if (Double.isNaN(best) || Math.abs(c - current) < Math.abs(best - current)) best = c;
        }
        if (!Double.isNaN(best)) return best;
        return Math.abs(wrapDeg(aim - MIN_DEG)) < Math.abs(wrapDeg(aim - MAX_DEG)) ? MIN_DEG : MAX_DEG;
    }

    static double wrapDeg(double d) {
        d = d % 360.0;
        if (d > 180) d -= 360;
        if (d <= -180) d += 360;
        return d;
    }

    boolean isAutoAim()    { return autoAim; }
    boolean isTargetFar()  { return targetFar; }
    double getCmdDeg()     { return cmdDeg; }
    double getEstDeg()     { return estDeg; }
    double getAimDeg()     { return aimDeg; }
    double getTrimDeg()    { return trimDeg; }
    double getDistanceIn() { return distanceIn; }
    String getStatus()     { return status; }
    boolean isClamped()    { return clamped; }
}
