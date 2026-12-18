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
 * No encoder: the servo goes where we tell it, and nothing notices a skipped tooth. So TurretMotion limits how fast
 * the command moves and changes direction. The servo can follow that, so "ready" = the command has reached the aim.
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
    static final double MIN_DEG = TuningValues.TURRET_MIN_DEG, MAX_DEG = TuningValues.TURRET_MAX_DEG;  // mechanical end +/-189.8

    // ---------------- Ready to shoot ----------------
    static final double SETTLE_S = TuningValues.TURRET_SETTLE_S;   // on target this long before shooting
    static final double AIM_TOL_DEG = 2.0;          // to shoot: command within this of the aim (not stuck at a limit)
    static final double READY_MAX_SPEED = 60.0;     // deg/s, don't start a volley while the turret is still swinging

    // ---------------- Automatic cell choice ----------------
    // The HIVE middle (y = 72) splits the field: on the audience half aim at the audience cell, on the far half at the
    // far cell. That is always the nearest one. The turret must be this far past the middle before it switches.
    static final double CELL_SWITCH_MARGIN_IN = 3.0;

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
    private final TurretMotion motion = new TurretMotion(MIN_DEG, MAX_DEG,
            TuningValues.TURRET_MAX_SPEED, TuningValues.TURRET_MAX_ACCEL);
    private boolean started = false, autoAim = true, targetFar;
    private boolean lastToggle = false;
    private double aimDeg = 0, trimDeg = 0, lipDistanceIn = 0;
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
        servo.setPosition(toPosition(motion.getCmdDeg()));
        started = true;
        timer.reset();
    }

    static double toPosition(double turretDeg) { return Range.clip(FORWARD_POS + turretDeg / DEG_PER_SERVO_RANGE, 0, 1); }

    /**
     * @param autoAimToggle  button (edge-detected here)
     * @param holdFar, holdAudience  override: aim at this cell while held. Neither held = the robot's side decides
     * @param lockCell  true while balls are being fed: the automatic choice doesn't switch cells mid-volley
     * @param manual  -1 / 0 / +1: turn right / hold / turn left (manual mode only)
     * @param trimStick  -1..1, stick right = aim more to the right
     */
    void update(boolean autoAimToggle, boolean holdFar, boolean holdAudience, boolean lockCell, double manual,
                double trimStick, boolean trimReset, Field.Alliance alliance, double xIn, double yIn, double headingRad, boolean poseOk) {
        double dt = Range.clip(timer.seconds(), 1e-3, 0.1);
        timer.reset();

        if (autoAimToggle && !lastToggle) autoAim = !autoAim;
        lastToggle = autoAimToggle;
        trimDeg = Range.clip(trimDeg - trimStick * TRIM_RATE_DEG_S * dt, -MAX_TRIM_DEG, MAX_TRIM_DEG);
        if (trimReset) trimDeg = 0;

        // Aim (always computed, so it can be checked on telemetry in manual mode)
        double cos = Math.cos(headingRad), sin = Math.sin(headingRad);
        double tx = xIn + TURRET_OFFSET_FORWARD_IN * cos - TURRET_OFFSET_LEFT_IN * sin;
        double ty = yIn + TURRET_OFFSET_FORWARD_IN * sin + TURRET_OFFSET_LEFT_IN * cos;
        // Which cell: the driver's L1 / R1 (held) wins. Otherwise the side of the field the turret is on decides, with
        // a 3 in dead zone around the middle so it doesn't flicker there. During a volley (lockCell) it never switches,
        // so balls of one volley all go to the same cell. With bad odometry we don't trust ty, so we keep the old cell.
        if (holdFar) targetFar = true;
        else if (holdAudience) targetFar = false;
        else if (poseOk && !lockCell) {
            if (ty > Field.SIZE_IN / 2 + CELL_SWITCH_MARGIN_IN) targetFar = true;
            else if (ty < Field.SIZE_IN / 2 - CELL_SWITCH_MARGIN_IN) targetFar = false;
        }
        double dx = Field.cellX(alliance) - tx;
        double dy = Field.cellY(alliance, targetFar) - ty;
        // Distance for the shooter rpm (near or far speed, TuningValues.shooterRpm): to the cell's bottom lip, not to the
        // aim point inside the cell.
        lipDistanceIn = Math.hypot(dx, Field.cellLipY(targetFar) - ty);
        aimDeg = wrapDeg(Math.toDegrees(Math.atan2(dy, dx) - headingRad) + trimDeg);

        if (!started) return;   // nothing may move before START
        // Move the turret. TurretMotion does the smoothing and picks which way round to go.
        if (autoAim && poseOk) {
            motion.track(aimDeg, dt);
            clamped = Math.abs(wrapDeg(motion.getGoalDeg() - aimDeg)) > AIM_TOL_DEG;
            status = clamped ? "AUTO: aim is past the cable limit" : "AUTO";
        } else {
            motion.manual(autoAim ? 0 : manual, MANUAL_DEG_S, dt);
            clamped = false;
            status = autoAim ? "AUTO: no odometry, holding" : "MANUAL (D-pad left/right)";
        }
        servo.setPosition(toPosition(motion.getCmdDeg()));
        // "Ready" timer: restarts whenever the turret is more than 2 deg away or still swinging fast. isReady() needs
        // it to have run SETTLE_S without a restart. There is no encoder, so we trust that the servo follows the
        // smooth command closely (true as long as TURRET_MAX_SPEED is below the servo's real top speed).
        if (Math.abs(motion.getErrorDeg()) > AIM_TOL_DEG || Math.abs(motion.getSpeed()) > READY_MAX_SPEED) settleTimer.reset();
    }

    /** Ready to shoot: on target and calm for SETTLE_S, and in auto not stuck at a cable limit. */
    boolean isReady() {
        if (!started || settleTimer.seconds() < SETTLE_S) return false;
        return !autoAim || !clamped;
    }

    static double wrapDeg(double d) { return TurretMotion.wrapDeg(d); }

    void setAutoAim(boolean on) { autoAim = on; }
    boolean isAutoAim()    { return autoAim; }
    boolean isTargetFar()  { return targetFar; }
    double getCmdDeg()     { return motion.getCmdDeg(); }
    double getAimDeg()     { return aimDeg; }
    double getTrimDeg()    { return trimDeg; }
    /** Turret centre to the chosen cell's bottom lip, in metres (picks the near or far shooter rpm). */
    double getLipDistanceM() { return lipDistanceIn * 0.0254; }
    String getStatus()     { return status; }
    boolean isClamped()    { return clamped; }
}
