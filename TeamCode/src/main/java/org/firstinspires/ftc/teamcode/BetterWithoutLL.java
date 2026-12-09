package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import com.qualcomm.hardware.lynx.LynxModule;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name = "BWLL", group = "At")
public class BetterWithoutLL extends OpMode {
    private Control control;
    private Drive drive;
    private Intake intake;
    private PollenShooter pollenShooter;
    private PollenHolder pollenHolder;
    private Telemetry display;
    private HiveAim.Alliance alliance = HiveAim.Alliance.RED;

    @Override
    public void init() {
        control       = new Control();
        // Read all hub sensors in one go each loop: faster loops, so the turret reacts sooner.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        drive         = new Drive(hardwareMap);
        intake        = new Intake(hardwareMap);
        pollenShooter = new PollenShooter(hardwareMap);
        pollenHolder  = new PollenHolder(hardwareMap);
        display       = new Telemetry(telemetry);
    }

    @Override
    public void init_loop() {
        // Pick the alliance before START: D-pad left = RED, D-pad right = BLUE (gamepad 1 or 2).
        if (gamepad1.dpad_left  || gamepad2.dpad_left)  alliance = HiveAim.Alliance.RED;
        if (gamepad1.dpad_right || gamepad2.dpad_right) alliance = HiveAim.Alliance.BLUE;
        telemetry.addData("Alliance (D-pad left RED / right BLUE)", alliance);
        telemetry.addLine("Start spot: back against the alliance wall, facing the HIVE,");
        telemetry.addLine("right side (RED) touching the FLOWER on that wall.");
        telemetry.addData("Pinpoint status", drive.getStatus());
        telemetry.update();
    }

    @Override
    public void loop() {
        control.update(gamepad1, gamepad2);
        drive.update(control);
        intake.update(control);
        pollenShooter.update(control, drive, alliance);
        pollenHolder.update(control);
        display.update(drive, pollenShooter, intake, pollenHolder, alliance);
    }

    @Override
    public void start() {
        drive.start(alliance);
        pollenShooter.start(alliance);
    }
}

class Control {
    static final double DEADBAND = 0.02;
    static final double TURN_SCALE = 0.80;
    double forward, right, rotate;
    boolean resetYaw;        // A
    boolean intakeToggle;    // B
    boolean pollenToggle;    // X
    boolean transferToggle;  // R1
    boolean ringForward;     // G1 or G2 D-pad right (hold)
    boolean ringReverse;     // G1 or G2 D-pad left (hold)
    boolean tuneNext;        // gamepad2 right bumper: select next gain
    boolean tuneUp;          // gamepad2 D-pad up
    boolean tuneDown;        // gamepad2 D-pad down
    boolean holderToggle;    // L1: pollen stopper (PH) open / closed
    boolean intakeStop;      // G1 D-pad down: intake AND transfer off
    boolean holderDown;      // G1 left trigger: stopper position -0.01 (tuning)
    boolean holderUp;        // G1 right trigger: stopper position +0.01 (tuning)
    boolean autoTransferToggle; // G1 D-pad up: auto transfer (from intake current) on / off
    boolean driveToTarget;   // Y (hold), only if Drive.ENABLE_DRIVE_TO_TARGET
    boolean driveModeToggle; // Share / Back: field-relative <-> robot-relative
    boolean turretSnapLeft;  // G2 X: turret jumps to +90 (left), speed test
    boolean turretSnapCenter;// G2 Y: turret jumps to 0
    boolean turretSnapRight; // G2 B: turret jumps to -90 (right)
    boolean autoAimToggle;   // G2 A: turret auto-aim at the HIVE on / off
    boolean cellToggle;      // G2 L1: aim at the other HIVE cell (audience side / far side)

    void update(Gamepad g, Gamepad g2) {
        forward = deadband(-g.left_stick_y);
        right   = deadband(g.left_stick_x);
        rotate  = deadband(g.right_stick_x) * TURN_SCALE;

        resetYaw        = g.a;
        intakeToggle    = g.b;
        pollenToggle    = g.x;
        transferToggle  = g.right_bumper;
        ringForward     = g.dpad_right || g2.dpad_right;
        ringReverse     = g.dpad_left  || g2.dpad_left;
        tuneNext        = g2.right_bumper;
        tuneUp          = g2.dpad_up;
        tuneDown        = g2.dpad_down;
        holderToggle    = g.left_bumper;
        intakeStop      = g.dpad_down;
        holderDown      = g.left_trigger  > 0.5;
        holderUp        = g.right_trigger > 0.5;
        autoTransferToggle = g.dpad_up;
        driveToTarget   = g.y;
        driveModeToggle = g.back;
        turretSnapLeft   = g2.x;
        turretSnapCenter = g2.y;
        turretSnapRight  = g2.b;
        autoAimToggle    = g2.a;
        cellToggle       = g2.left_bumper;
    }

    private double deadband(double value) {
        if (Math.abs(value) < DEADBAND) return 0;
        double scaled = (Math.abs(value) - DEADBAND) / (1.0 - DEADBAND);
        return Math.signum(value) * scaled * scaled;
    }
}

/**
 * Mecanum drive. Two implementations behind one switch:
 *  - USE_PEDRO = false: the hand-written drive that already ran on the robot (default, safest).
 *  - USE_PEDRO = true:  Pedro Pathing teleop (not yet tested on the robot).
 * Both read heading from the Pinpoint "DE". Share/Back toggles field-relative <-> robot-relative.
 */
class Drive {
    static final boolean USE_PEDRO = false;
    static final boolean ENABLE_DRIVE_TO_TARGET = false;   // Y button, Pedro only. Keep off until Pedro is tuned.
    static final double HEADING_SIGN = 1.0;                // -1.0 if field-relative feels mirrored

    // Pedro
    private Follower follower;
    private boolean autoActive = false;
    private static final Pose TARGET = new Pose(36, 0, Math.toRadians(0));   // example, change before enabling

    // Hand-written
    private DcMotor frontLeft, frontRight, rearLeft, rearRight;
    private GoBildaPinpointDriver odo;
    private double headingOffsetRad = 0;

    private boolean fieldRelative = true;
    private boolean lastToggle = false;

    Drive(HardwareMap hardwareMap) {
        if (USE_PEDRO) {
            follower = Constants.createFollower(hardwareMap);
            follower.setStartingPose(new Pose(0, 0, 0));
            return;
        }
        frontLeft  = hardwareMap.get(DcMotor.class, "LF");
        frontRight = hardwareMap.get(DcMotor.class, "RF");
        rearLeft   = hardwareMap.get(DcMotor.class, "LR");
        rearRight  = hardwareMap.get(DcMotor.class, "RR");
        odo        = hardwareMap.get(GoBildaPinpointDriver.class, "DE");

        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        rearLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        rearRight.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, rearLeft, rearRight}) {
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Same Pinpoint setup as SimpleAuto (CAD offsets, strafe pod reversed, checked 2026-12-03).
        // The turret auto-aim needs correct X/Y, not only the heading.
        odo.setOffsets(0.0, 32.0, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        odo.resetPosAndIMU();   // robot must be still for a moment after INIT
    }

    void start(HiveAim.Alliance alliance) {
        if (USE_PEDRO) { follower.startTeleopDrive(); return; }
        // The robot is on the start spot: tell the Pinpoint where that is on the field.
        double h = HiveAim.startHeadingDeg(alliance);
        odo.setPosition(new Pose2D(DistanceUnit.INCH, HiveAim.startX(alliance), HiveAim.startY(alliance),
                AngleUnit.DEGREES, h));
        headingOffsetRad = Math.toRadians(h);   // field-relative drive: "forward" = away from the driver
    }

    // Field pose for the turret aim (inches, radians). Hand-written drive only.
    double getXIn()       { return USE_PEDRO ? follower.getPose().getX() : odo.getPosition().getX(DistanceUnit.INCH); }
    double getYIn()       { return USE_PEDRO ? follower.getPose().getY() : odo.getPosition().getY(DistanceUnit.INCH); }
    double getHeadingRad(){ return USE_PEDRO ? follower.getHeading() : odo.getPosition().getHeading(AngleUnit.RADIANS); }
    // Field-frame velocities from the Pinpoint (in/s, rad/s), used to aim ahead while driving.
    double getVelXIn()    { return USE_PEDRO ? 0 : odo.getVelX(DistanceUnit.INCH); }
    double getVelYIn()    { return USE_PEDRO ? 0 : odo.getVelY(DistanceUnit.INCH); }
    double getTurnRateRad(){ return USE_PEDRO ? 0 : odo.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS); }
    boolean isPoseOk()    { return !USE_PEDRO && odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY; }

    void update(Control c) {
        if (c.driveModeToggle && !lastToggle) fieldRelative = !fieldRelative;
        lastToggle = c.driveModeToggle;

        if (USE_PEDRO) updatePedro(c);
        else updateHandWritten(c);
    }

    private void updatePedro(Control c) {
        follower.update();   // must run every loop

        if (c.resetYaw) {    // reset field heading, keep position
            Pose p = follower.getPose();
            follower.setPose(new Pose(p.getX(), p.getY(), 0));
        }

        boolean wantAuto = ENABLE_DRIVE_TO_TARGET && c.driveToTarget;
        if (wantAuto && !autoActive) {
            PathChain path = follower.pathBuilder()
                    .addPath(new BezierLine(follower.getPose(), TARGET))
                    .setLinearHeadingInterpolation(follower.getHeading(), TARGET.getHeading())
                    .build();
            follower.followPath(path);
            autoActive = true;
        } else if (!wantAuto && autoActive) {
            follower.startTeleopDrive();   // button released: back to manual
            autoActive = false;
        }

        if (!autoActive) {
            // Pedro: strafe + = left, turn + = counter-clockwise, so both flip. 4th arg = isRobotCentric.
            follower.setTeleOpDrive(c.forward, -c.right, -c.rotate, !fieldRelative);
        }
    }

    private void updateHandWritten(Control c) {
        odo.update();   // every loop

        if (c.resetYaw) {
            headingOffsetRad = odo.getPosition().getHeading(AngleUnit.RADIANS);
        }

        if (fieldRelative) {
            double theta = Math.atan2(c.forward, c.right);
            double r = Math.hypot(c.right, c.forward);
            theta = AngleUnit.normalizeRadians(theta - getFieldHeadingRad());
            mecanum(r * Math.sin(theta), r * Math.cos(theta), c.rotate);
        } else {
            mecanum(c.forward, c.right, c.rotate);
        }
    }

    private double getFieldHeadingRad() {
        return AngleUnit.normalizeRadians(
                HEADING_SIGN * (odo.getPosition().getHeading(AngleUnit.RADIANS) - headingOffsetRad));
    }

    private void mecanum(double forward, double right, double rotate) {
        double fl = forward + right + rotate;
        double fr = forward - right - rotate;
        double bl = forward - right + rotate;
        double br = forward + right - rotate;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br))));
        frontLeft.setPower(fl / max);
        frontRight.setPower(fr / max);
        rearLeft.setPower(bl / max);
        rearRight.setPower(br / max);
    }

    String getMode() { return (USE_PEDRO ? "Pedro, " : "") + (fieldRelative ? "FIELD-relative" : "ROBOT-relative"); }

    double getHeadingDegrees() {
        return USE_PEDRO ? Math.toDegrees(follower.getHeading()) : Math.toDegrees(getFieldHeadingRad());
    }
    double getRawHeadingDegrees() {
        return USE_PEDRO ? Math.toDegrees(follower.getHeading()) : odo.getPosition().getHeading(AngleUnit.DEGREES);
    }
    double getXmm() { return USE_PEDRO ? follower.getPose().getX() * 25.4 : odo.getPosition().getX(DistanceUnit.MM); }
    double getYmm() { return USE_PEDRO ? follower.getPose().getY() * 25.4 : odo.getPosition().getY(DistanceUnit.MM); }
    String getStatus() {
        if (USE_PEDRO) return autoActive ? "Pedro: following" : "Pedro: teleop";
        return odo.getDeviceStatus().toString();
    }
}

class Intake {
    static final double AUTO_TRANSFER_AMPS = 0.75;      // intake current that starts the transfer
    static final double AUTO_TRANSFER_SECONDS = 1.5;    // how long the auto transfer stays on. Change this.

    private final DcMotorEx intake;
    private final DcMotor transfer;
    private boolean lastIntakeButton = false;
    private boolean lastTransferButton = false;
    private boolean intakeOn = false;
    private boolean transferOn = false;      // manual toggle (R1)
    private boolean autoActive = false;      // automatic, from intake current
    private boolean autoEnabled = true;      // D-pad up toggles the auto transfer feature
    private boolean lastAutoButton = false;
    private boolean armed = true;           // true once the current has dropped below the threshold
    private double currentAmps = 0;
    private final ElapsedTime autoTimer = new ElapsedTime();

    Intake(HardwareMap hardwareMap) {
        intake   = hardwareMap.get(DcMotorEx.class, "IN");
        transfer = hardwareMap.get(DcMotor.class, "RT");
        // REVERSE = how the intake runs on the robot now (flipped 2026-12-03 because FORWARD ran the wrong way).
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    void update(Control c) {
        currentAmps = intake.getCurrent(CurrentUnit.AMPS);

        if (c.intakeToggle && !lastIntakeButton) {
            intakeOn = !intakeOn;
            intake.setPower(intakeOn ? 1.0 : 0.0);
        }
        if (c.transferToggle && !lastTransferButton) {
            transferOn = !transferOn;
        }
        lastIntakeButton = c.intakeToggle;
        lastTransferButton = c.transferToggle;

        // D-pad down: switch everything off (intake, manual transfer, auto transfer).
        if (c.intakeStop) {
            intakeOn = false;
            transferOn = false;
            autoActive = false;
            intake.setPower(0.0);
        }

        // Re-arm once the current has dropped below the threshold, so one high reading
        // can't start the transfer again right after the timer ends.
        if (currentAmps <= AUTO_TRANSFER_AMPS) armed = true;

        // D-pad up: auto transfer feature on / off
        if (c.autoTransferToggle && !lastAutoButton) {
            autoEnabled = !autoEnabled;
            if (!autoEnabled) autoActive = false;
        }
        lastAutoButton = c.autoTransferToggle;

        // Start: feature on, intake running, current above the threshold, and armed
        if (autoEnabled && intakeOn && armed && currentAmps > AUTO_TRANSFER_AMPS) {
            autoActive = true;
            armed = false;
            autoTimer.reset();
        }

        // Stop: time is up, or the intake was switched off
        if (autoActive && (!intakeOn || autoTimer.seconds() >= AUTO_TRANSFER_SECONDS)) {
            autoActive = false;
        }

        transfer.setPower((transferOn || autoActive) ? 1.0 : 0.0);
    }

    double getCurrentAmps() { return currentAmps; }
    boolean isAutoTransfer() { return autoActive; }
    boolean isAutoEnabled() { return autoEnabled; }
    boolean isIntakeOn() { return intakeOn; }
    boolean isTransferRunning() { return transferOn || autoActive; }
}

class PollenShooter {
    static final double SHOOTER_TARGET_RPM = 3300;
    static final double SHOOTER_CPR = 28;
    static final double SHOOTER_TARGET_TICKS_PER_SEC = SHOOTER_TARGET_RPM * SHOOTER_CPR / 60.0;
    static final double ENCODER_CPR = 8192.0;
    static final double GEAR_RATIO = 2.0;   // encoder turns per turret turn
    static final double COUNTS_PER_RING_REV = ENCODER_CPR * GEAR_RATIO;

    // PIDF gains, in motor power per tick/sec. Tune live with gamepad2, then paste the printed values here.
    static final int F = 0, P = 1, I = 2, D = 3;
    static final String[] NAMES = {"kF", "kP", "kI", "kD"};
    static final double[] STEPS = {0.00001, 0.0001, 0.000001, 0.00001};
    private final double[] gains = {0.00051, 0.0005, 0.0, 0.0};   // kF, kP, kI, kD
    private int selected = F;
    private boolean lastNext = false, lastUp = false, lastDown = false;

    private double integral = 0;
    private double lastMeasured = 0;
    private double power = 0;
    private final ElapsedTime timer = new ElapsedTime();

    private final DcMotorEx shooter;
    // PR turret servo: Swyft Torque in POSITION mode, programmed to 320 deg, PWM 500-2500 us.
    // Turret angle = servo angle x 70/59, so position = 0.5 + turretDeg / 379.7, range +/-189.8 deg.
    static final double TURRET_DEG_PER_POS = 379.7;
    static final double TURRET_MAX_DEG = 180.0;   // mechanical limit +/-189.8
    // Auto-aim looks this far ahead (pose + velocity x time), so the turret does not trail behind while
    // driving or turning. Turret still lags while moving -> raise; overshoots / leads when stopping -> lower.
    static final double AIM_LEAD_S = 0.15;
    static final double TURRET_SPEED_DEG_PER_S = 400;  // how fast the D-pad moves the target
    private final ServoImplEx rotator;
    private double turretDeg = 0;                        // 0 = center (position 0.5)
    private boolean autoAim = false, targetFar = false, lastAutoButton = false, lastCellButton = false;
    private double aimDeg = 0, distanceIn = 0;
    private String turretStatus = "MANUAL";
    private final ElapsedTime turretTimer = new ElapsedTime();
    private final DcMotor encoder;

    private boolean lastShooterButton = false;
    private boolean shooterOn = false;

    PollenShooter(HardwareMap hardwareMap) {
        shooter = hardwareMap.get(DcMotorEx.class, "PS");
        rotator = hardwareMap.get(ServoImplEx.class, "PR");   // configure PR as "Servo", not continuous
        encoder = hardwareMap.tryGet(DcMotor.class, "PE");   // null if PE is not in the robot config

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // Must be RUN_WITHOUT_ENCODER: the loop below sets the power itself,
        // and RUN_USING_ENCODER would add the hub's own velocity PID on top of it.
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        rotator.setPwmRange(new PwmControl.PwmRange(500, 2500));
        rotator.setDirection(Servo.Direction.FORWARD);   // same as TurretServo on GitHub (ae8052d); flip if D-pad right turns it the wrong way
        // No setPosition here, so the turret does not move during INIT. It goes to center on the first loop after START.

        if (encoder != null) {
            encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        timer.reset();
    }

    void start(HiveAim.Alliance alliance) {
        targetFar = HiveAim.startCellIsFar(alliance);   // the upward-facing cell at the start
    }

    void update(Control c, Drive drive, HiveAim.Alliance alliance) {
        tune(c);

        if (c.pollenToggle && !lastShooterButton) {
            shooterOn = !shooterOn;
        }
        lastShooterButton = c.pollenToggle;

        // PIDF velocity loop, runs every cycle
        double dt = Math.max(timer.seconds(), 1e-3);
        timer.reset();
        double measured = shooter.getVelocity();

        if (shooterOn) {
            double target = SHOOTER_TARGET_TICKS_PER_SEC;
            double error = target - measured;

            integral += error * dt;
            if (gains[I] > 0) {   // keep the I term from contributing more than 30% power
                double limit = 0.3 / gains[I];
                integral = Range.clip(integral, -limit, limit);
            }
            double derivative = -(measured - lastMeasured) / dt;   // on measurement, no kick when toggled

            power = gains[F] * target + gains[P] * error + gains[I] * integral + gains[D] * derivative;
            power = Range.clip(power, 0.0, 1.0);
        } else {
            power = 0;
            integral = 0;
        }
        shooter.setPower(power);
        lastMeasured = measured;

        // PR turret (position mode).
        double turretDt = Math.min(turretTimer.seconds(), 0.1);
        turretTimer.reset();
        if (c.autoAimToggle && !lastAutoButton) autoAim = !autoAim;
        if (c.cellToggle && !lastCellButton)    targetFar = !targetFar;
        lastAutoButton = c.autoAimToggle;
        lastCellButton = c.cellToggle;

        // Aim is always computed, so it can be checked on telemetry in manual mode too.
        boolean poseOk = drive.isPoseOk();
        double px = drive.getXIn() + drive.getVelXIn() * AIM_LEAD_S;
        double py = drive.getYIn() + drive.getVelYIn() * AIM_LEAD_S;
        double ph = drive.getHeadingRad() + drive.getTurnRateRad() * AIM_LEAD_S;
        aimDeg = HiveAim.turretAngleDeg(alliance, targetFar, px, py, ph);
        distanceIn = HiveAim.distanceIn(alliance, targetFar, drive.getXIn(), drive.getYIn());
        boolean manualInput = c.ringForward || c.ringReverse || c.turretSnapLeft || c.turretSnapCenter || c.turretSnapRight;
        if (manualInput) autoAim = false;   // any manual turret button takes over

        if (autoAim && poseOk) {
            turretDeg = HiveAim.chooseWithinLimits(aimDeg, turretDeg, TURRET_MAX_DEG);
            turretStatus = "AUTO-AIM at HIVE";
        } else {
            turretStatus = autoAim ? "AUTO: Pinpoint not ready, holding" : "MANUAL";
        }

        // Manual: hold D-pad right/left to move the target angle, release to stay there.
        if (c.ringForward) turretDeg -= TURRET_SPEED_DEG_PER_S * turretDt;   // right = clockwise (+deg is left, as in TurretServo)
        if (c.ringReverse) turretDeg += TURRET_SPEED_DEG_PER_S * turretDt;
        // Speed test: jump straight to a position, so the servo moves at its own full speed.
        if (c.turretSnapLeft)   turretDeg = 90;
        if (c.turretSnapCenter) turretDeg = 0;
        if (c.turretSnapRight)  turretDeg = -90;
        turretDeg = Range.clip(turretDeg, -TURRET_MAX_DEG, TURRET_MAX_DEG);
        rotator.setPosition(getTurretPosition());
    }

    private void tune(Control c) {
        if (c.tuneNext && !lastNext) selected = (selected + 1) % gains.length;
        if (c.tuneUp && !lastUp)     gains[selected] += STEPS[selected];
        if (c.tuneDown && !lastDown) gains[selected] = Math.max(0, gains[selected] - STEPS[selected]);
        lastNext = c.tuneNext;
        lastUp = c.tuneUp;
        lastDown = c.tuneDown;
    }

    double getTurretDeg() { return turretDeg; }
    double getAimDeg() { return aimDeg; }
    double getDistanceIn() { return distanceIn; }
    boolean isTargetFar() { return targetFar; }
    String getTurretStatus() { return turretStatus; }
    double getTurretPosition() { return Range.clip(0.5 + turretDeg / TURRET_DEG_PER_POS, 0.0, 1.0); }

    double getAngleDegrees() {
        if (encoder == null) return Double.NaN;   // PE not configured
        return encoder.getCurrentPosition() * 360.0 / COUNTS_PER_RING_REV;
    }

    double getShooterRpm() {
        return shooter.getVelocity() * 60.0 / SHOOTER_CPR;
    }

    double getPower() { return power; }
    String getSelectedName() { return NAMES[selected]; }
    double getGain(int i) { return gains[i]; }
}

class PollenHolder {
    static final double HOLD_POS = 1.0;      // closed, tuned on the robot 2026-12-04
    static final double RELEASE_POS = 0.5;

    static final double TUNE_STEP = 0.01;     // G1 left/right trigger: nudge the current position

    private final Servo holder;
    private boolean lastButton = false;
    private boolean lastDown = false, lastUp = false;
    private boolean released = false;
    private double holdPos = HOLD_POS;       // live values, start from the constants above
    private double releasePos = RELEASE_POS;

    PollenHolder(HardwareMap hardwareMap) {
        holder = hardwareMap.tryGet(Servo.class, "PH");   // null if the stopper servo is not on the robot yet
        if (holder != null) holder.setPosition(holdPos);
    }

    void update(Control c) {
        if (c.holderToggle && !lastButton) {
            released = !released;
        }
        lastButton = c.holderToggle;

        // Tuning: triggers move whichever position (OPEN or closed) the stopper is in now.
        double step = 0;
        if (c.holderDown && !lastDown) step = -TUNE_STEP;
        if (c.holderUp && !lastUp)     step = TUNE_STEP;
        lastDown = c.holderDown;
        lastUp = c.holderUp;
        if (released) releasePos = Range.clip(releasePos + step, 0.0, 1.0);
        else          holdPos    = Range.clip(holdPos + step, 0.0, 1.0);

        if (holder != null) holder.setPosition(released ? releasePos : holdPos);
    }

    boolean isReleased() { return released; }
    boolean isPresent() { return holder != null; }
    double getHoldPos() { return holdPos; }
    double getReleasePos() { return releasePos; }
}

class Telemetry {
    private final org.firstinspires.ftc.robotcore.external.Telemetry telemetry;

    Telemetry(org.firstinspires.ftc.robotcore.external.Telemetry telemetry) {
        this.telemetry = telemetry;
    }

    void update(Drive drive, PollenShooter pollenShooter, Intake intake, PollenHolder pollenHolder,
                HiveAim.Alliance alliance) {
        telemetry.addLine("2. A = turret auto-aim at HIVE on/off, L1 = other cell (D-pad or X/Y/B = manual)");
        telemetry.addData("Turret", "%s, %s, cell %s", pollenShooter.getTurretStatus(), alliance,
                pollenShooter.isTargetFar() ? "FAR" : "AUDIENCE");
        telemetry.addData("Turret aim / cmd (deg)", "%.1f / %.1f", pollenShooter.getAimDeg(), pollenShooter.getTurretDeg());
        telemetry.addData("Robot X / Y (in), heading (deg)", "%.1f / %.1f, %.1f",
                drive.getXIn(), drive.getYIn(), Math.toDegrees(drive.getHeadingRad()));
        telemetry.addData("Distance to cell (in)", "%.0f", pollenShooter.getDistanceIn());
        telemetry.addLine("1. Left joystick = robot direction");
        telemetry.addLine("1. Right joystick = turn robot");
        telemetry.addLine("1+2. D-pad right/left = turn turret PR (position servo, holds when released)");
        telemetry.addLine("2. X / Y / B = turret jump to left 90 / center / right 90 (speed test)");
        telemetry.addLine("1. A (✕) = reset field heading");
        telemetry.addLine("1. Share/Back = toggle field / robot relative");
        if (Drive.ENABLE_DRIVE_TO_TARGET) telemetry.addLine("1. △ hold = drive to target");
        telemetry.addData("Drive mode", drive.getMode());
        telemetry.addLine("1. ○ = intake");
        telemetry.addLine("1. □ = shooter");
        telemetry.addLine("1. R1 = transfer");
        telemetry.addLine("1. L1 = pollen stopper (open / closed)");
        telemetry.addLine("1. D-pad down = intake + transfer OFF");
        telemetry.addLine("1. D-pad up = auto transfer on / off");
        telemetry.addData("Auto transfer", intake.isAutoEnabled() ? "ENABLED" : "DISABLED");
        telemetry.addLine("2. R1 = select, D-pad up/down = change selected");
        telemetry.addData("Pinpoint status", drive.getStatus());
        telemetry.addData("Raw heading (deg)", "%.1f", drive.getRawHeadingDegrees());
        telemetry.addData("Field heading (deg)", "%.1f", drive.getHeadingDegrees());
        telemetry.addData("Odo X / Y (mm)", "%.0f / %.0f", drive.getXmm(), drive.getYmm());
        telemetry.addData("Turret target (deg) / servo pos", "%.1f / %.3f",
                pollenShooter.getTurretDeg(), pollenShooter.getTurretPosition());
        telemetry.addData("Rotator encoder PE (deg)", "%.1f", pollenShooter.getAngleDegrees());
        telemetry.addData("Shooter RPM", "%.0f", pollenShooter.getShooterRpm());
        telemetry.addData("Shooter target RPM", "%.0f", PollenShooter.SHOOTER_TARGET_RPM);
        telemetry.addData("Shooter power", "%.2f", pollenShooter.getPower());
        telemetry.addData("Tuning: selected", pollenShooter.getSelectedName());
        telemetry.addData("kF / kP / kI / kD", "%.6f / %.6f / %.6f / %.6f",
                pollenShooter.getGain(PollenShooter.F), pollenShooter.getGain(PollenShooter.P),
                pollenShooter.getGain(PollenShooter.I), pollenShooter.getGain(PollenShooter.D));
        telemetry.addData("Intake current (A)", "%.2f", intake.getCurrentAmps());
        telemetry.addData("Intake", intake.isIntakeOn() ? "ON" : "off");
        telemetry.addData("Pollen stopper", !pollenHolder.isPresent() ? "NOT CONFIGURED (PH)"
                : pollenHolder.isReleased() ? "OPEN" : "closed");
        telemetry.addLine("1. L2 / R2 = stopper position -0.01 / +0.01 (tuning)");
        telemetry.addData("Stopper closed / open pos", "%.2f / %.2f",
                pollenHolder.getHoldPos(), pollenHolder.getReleasePos());
        telemetry.addData("Transfer", intake.isTransferRunning()
                ? (intake.isAutoTransfer() ? "ON (auto, intake current)" : "ON (manual)") : "off");
    }
}