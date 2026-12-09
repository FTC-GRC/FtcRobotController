package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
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
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name = "BWLL", group = "At")
public class BetterWithoutLL extends OpMode {
    private Control control;
    private Drive drive;
    private Intake intake;
    private PollenShooter pollenShooter;
    private PollenHolder pollenHolder;
    private Turret turret;
    private Telemetry display;

    private Field.Alliance alliance = Field.Alliance.RED;
    private final ElapsedTime initTimer = new ElapsedTime();
    private boolean startPoseSet = false;

    @Override
    public void init() {
        control       = new Control();
        drive         = new Drive(hardwareMap);
        intake        = new Intake(hardwareMap);
        pollenShooter = new PollenShooter(hardwareMap);
        pollenHolder  = new PollenHolder(hardwareMap);
        turret        = new Turret(hardwareMap, alliance);
        display       = new Telemetry(telemetry);
        initTimer.reset();
    }

    /** INIT: pick the alliance, then put the start pose into the Pinpoint. Nothing moves here (G403). */
    @Override
    public void init_loop() {
        Field.Alliance before = alliance;
        if (gamepad1.dpad_left  || gamepad2.dpad_left)  alliance = Field.Alliance.RED;    // RED is on the left in the manual's figure
        if (gamepad1.dpad_right || gamepad2.dpad_right) alliance = Field.Alliance.BLUE;
        if (alliance != before) { startPoseSet = false; turret.setAlliance(alliance); }

        // resetPosAndIMU() in Drive takes ~0.25 s; set the start pose after it has finished.
        if (!startPoseSet && initTimer.seconds() > 0.5) {
            drive.setStartPose(alliance);
            startPoseSet = true;
        }
        drive.updateOdometryOnly();

        telemetry.addLine("INIT: D-pad LEFT = RED, D-pad RIGHT = BLUE");
        telemetry.addData("Alliance", alliance);
        telemetry.addLine("Robot must be on the START SPOT (against our wall, next to the FLOWER)");
        telemetry.addLine("and the shooter must point at its start mark (Turret.START_ANGLE_DEG).");
        telemetry.addData("Pinpoint status", drive.getStatus());
        telemetry.addData("Pose X / Y (in) / heading", "%.1f / %.1f / %.1f",
                drive.getXIn(), drive.getYIn(), Math.toDegrees(drive.getHeadingRad()));
        telemetry.addData("Start pose set", startPoseSet);
        telemetry.update();
    }

    @Override
    public void loop() {
        control.update(gamepad1, gamepad2);
        if (control.resetPose) drive.setStartPose(alliance);   // drive back to the start spot, then press
        drive.update(control);
        intake.update(control);
        pollenShooter.update(control);
        pollenHolder.update(control);
        turret.update(control, alliance, drive.getXIn(), drive.getYIn(), drive.getHeadingRad(),
                drive.getHeadingVelocityDegS(), drive.isPoseOk());
        display.update(drive, pollenShooter, intake, turret, alliance);
    }

    @Override
    public void start() {
        if (!startPoseSet) { drive.setStartPose(alliance); startPoseSet = true; }
        drive.start();
    }

    @Override
    public void stop() {
        turret.stop();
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
    boolean turretLeft;      // G1 or G2 D-pad left (hold), manual turret only
    boolean turretRight;     // G1 or G2 D-pad right (hold), manual turret only
    boolean autoAimToggle;   // G2 Y: auto-aim on/off
    boolean cellFar;         // G2 D-pad up: aim at the far cell (away from the audience)
    boolean cellAudience;    // G2 D-pad down: aim at the audience-side cell
    double  trim;            // G2 right stick x: aim trim (right = aim more to the right)
    boolean trimReset;       // G2 right stick button: trim back to 0
    boolean resetPose;       // G2 Back: robot is on the start spot, reset odometry to the start pose
    boolean tuneNext;        // gamepad2 right bumper: select next gain
    boolean tuneUp;          // gamepad2 L1 held + D-pad up
    boolean tuneDown;        // gamepad2 L1 held + D-pad down
    boolean kpUp;            // gamepad2 L1 held + D-pad right: turret auto-aim KP x1.25
    boolean kpDown;          // gamepad2 L1 held + D-pad left:  turret auto-aim KP x0.8
    boolean holderToggle;    // L1
    boolean driveToTarget;   // Y (hold), only if Drive.ENABLE_DRIVE_TO_TARGET
    boolean driveModeToggle; // Share / Back: field-relative <-> robot-relative
    boolean reverseIntake;   // G2 A (not used yet)
    boolean reverseTransfer; // G2 B (not used yet)

    void update(Gamepad g, Gamepad g2) {
        forward = deadband(-g.left_stick_y);
        right   = deadband(g.left_stick_x);
        rotate  = deadband(g.right_stick_x) * TURN_SCALE;

        resetYaw        = g.a;
        intakeToggle    = g.b;
        pollenToggle    = g.x;
        transferToggle  = g.right_bumper;
        turretLeft      = g.dpad_left  || (g2.dpad_left  && !g2.left_bumper);
        turretRight     = g.dpad_right || (g2.dpad_right && !g2.left_bumper);
        autoAimToggle   = g2.y;
        cellFar         = g2.dpad_up   && !g2.left_bumper;
        cellAudience    = g2.dpad_down && !g2.left_bumper;
        trim            = deadband(g2.right_stick_x);
        trimReset       = g2.right_stick_button;
        resetPose       = g2.back;
        tuneNext        = g2.right_bumper;
        tuneUp          = g2.dpad_up   && g2.left_bumper;
        tuneDown        = g2.dpad_down && g2.left_bumper;
        kpUp            = g2.dpad_right && g2.left_bumper;
        kpDown          = g2.dpad_left  && g2.left_bumper;
        holderToggle    = g.left_bumper;
        driveToTarget   = g.y;
        driveModeToggle = g.back;
        reverseIntake   = g2.a;
        reverseTransfer = g2.b;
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

        // Pod offsets measured in the CAD (2026-12-02) from the drivetrain centre (midway between the front and back
        // axles, on the centre line): forward (X) pod 0.0 mm sideways, strafe (Y) pod 32.0 mm in FRONT of the centre.
        odo.setOffsets(0.0, 32.0, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);   // strafe pod reversed 2026-12-03: pushing left read Y down
        odo.resetPosAndIMU();   // robot must be still for a moment after INIT
    }

    void start() {
        if (USE_PEDRO) follower.startTeleopDrive();
    }

    /**
     * Tells the odometry where the robot is: the start spot for this alliance (Field class).
     * Also points field-relative driving away from our driver station.
     */
    void setStartPose(Field.Alliance alliance) {
        double x = Field.startX(alliance), y = Field.startY(alliance);
        double h = Math.toRadians(Field.startHeadingDeg(alliance));
        if (USE_PEDRO) {
            follower.setPose(new Pose(x, y, h));   // untested: Pedro's own field frame may differ
        } else {
            odo.setPosition(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, h));
        }
        headingOffsetRad = Math.toRadians(Field.driverHeadingDeg(alliance));
    }

    /** INIT only: refresh the pose for telemetry without driving. */
    void updateOdometryOnly() {
        if (USE_PEDRO) follower.update(); else odo.update();
    }

    // Field pose (inches, radians, counter-clockwise), read once per loop by update().
    double getXIn() { return USE_PEDRO ? follower.getPose().getX() : odo.getPosition().getX(DistanceUnit.INCH); }
    double getYIn() { return USE_PEDRO ? follower.getPose().getY() : odo.getPosition().getY(DistanceUnit.INCH); }
    double getHeadingRad() { return USE_PEDRO ? follower.getHeading() : odo.getPosition().getHeading(AngleUnit.RADIANS); }
    double getHeadingVelocityDegS() {
        return USE_PEDRO ? 0 : odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
    }
    // Field-frame velocities from the Pinpoint (in/s, rad/s), used to aim ahead while driving (from BWLL d3820d9).
    double getVelXIn()     { return USE_PEDRO ? 0 : odo.getVelX(DistanceUnit.INCH); }
    double getVelYIn()     { return USE_PEDRO ? 0 : odo.getVelY(DistanceUnit.INCH); }
    double getTurnRateRad(){ return USE_PEDRO ? 0 : odo.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS); }
    boolean isPoseOk() {
        return USE_PEDRO || odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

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
    private boolean armed = true;            // true once the current has dropped below the threshold
    private double currentAmps = 0;
    private final ElapsedTime autoTimer = new ElapsedTime();

    Intake(HardwareMap hardwareMap) {
        intake   = hardwareMap.get(DcMotorEx.class, "IN");
        transfer = hardwareMap.get(DcMotor.class, "RT");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);   // flipped 2026-12-03 (Eva): intake ran the wrong way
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

        // Re-arm once the current has dropped below the threshold, so one high reading
        // can't start the transfer again right after the timer ends.
        if (currentAmps <= AUTO_TRANSFER_AMPS) armed = true;

        // Start: intake running, current above the threshold, and armed
        if (intakeOn && armed && currentAmps > AUTO_TRANSFER_AMPS) {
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
    boolean isTransferRunning() { return transferOn || autoActive; }
}

class PollenShooter {
    static final double SHOOTER_TARGET_RPM = 3300;
    static final double SHOOTER_CPR = 28;
    static final double SHOOTER_TARGET_TICKS_PER_SEC = SHOOTER_TARGET_RPM * SHOOTER_CPR / 60.0;
    // The turret ("PR" servo, "PE" encoder) is in Turret.java.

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

    private boolean lastShooterButton = false;
    private boolean shooterOn = false;

    PollenShooter(HardwareMap hardwareMap) {
        shooter = hardwareMap.get(DcMotorEx.class, "PS");

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // Must be RUN_WITHOUT_ENCODER: the loop below sets the power itself,
        // and RUN_USING_ENCODER would add the hub's own velocity PID on top of it.
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        timer.reset();
    }

    void update(Control c) {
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
    }

    private void tune(Control c) {
        if (c.tuneNext && !lastNext) selected = (selected + 1) % gains.length;
        if (c.tuneUp && !lastUp)     gains[selected] += STEPS[selected];
        if (c.tuneDown && !lastDown) gains[selected] = Math.max(0, gains[selected] - STEPS[selected]);
        lastNext = c.tuneNext;
        lastUp = c.tuneUp;
        lastDown = c.tuneDown;
    }

    double getShooterRpm() {
        return shooter.getVelocity() * 60.0 / SHOOTER_CPR;
    }

    double getPower() { return power; }
    String getSelectedName() { return NAMES[selected]; }
    double getGain(int i) { return gains[i]; }
}

class PollenHolder {
    static final double HOLD_POS = 0.0;      // tune these on the robot
    static final double RELEASE_POS = 0.5;

    private final Servo holder;
    private boolean lastButton = false;
    private boolean released = false;

    PollenHolder(HardwareMap hardwareMap) {
        holder = hardwareMap.get(Servo.class, "PH");
        holder.setPosition(HOLD_POS);
    }

    void update(Control c) {
        if (c.holderToggle && !lastButton) {
            released = !released;
            holder.setPosition(released ? RELEASE_POS : HOLD_POS);
        }
        lastButton = c.holderToggle;
    }

    boolean isReleased() { return released; }
}

class Telemetry {
    private final org.firstinspires.ftc.robotcore.external.Telemetry telemetry;

    Telemetry(org.firstinspires.ftc.robotcore.external.Telemetry telemetry) {
        this.telemetry = telemetry;
    }

    void update(Drive drive, PollenShooter pollenShooter, Intake intake, Turret turret, Field.Alliance alliance) {
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Turret", turret.getStatus());
        telemetry.addData("ROBOT HEADING (must change when the robot turns)", "%.1f deg, turning %.0f deg/s",
                Math.toDegrees(drive.getHeadingRad()), drive.getHeadingVelocityDegS());
        telemetry.addData("Aiming at", (turret.isTargetFar() ? "FAR" : "AUDIENCE") + " cell, %.0f in away", turret.getDistanceIn());
        telemetry.addData("Turret angle / target (deg)", "%.1f / %.1f", turret.getAngleDeg(), turret.getTargetDeg());
        telemetry.addData("Turret encoder PE (raw counts)", turret.getRawCounts());
        telemetry.addData("Aim (deg) / trim (deg) / power", "%.1f / %.1f / %.2f", turret.getAimDeg(), turret.getTrimDeg(), turret.getPower());
        telemetry.addData("Turret KP (G2 L1 + D-pad right/left)", "%.4f", turret.getKp());
        telemetry.addData("Turret error / speed (deg, deg/s)", "%.1f / %.0f", turret.getErrDeg(), turret.getSpeedDegS());
        telemetry.addData("Turret deg/s per power", "%.0f%s", turret.getDegSPerPower(), turret.isLearned() ? " (measured)" : " (guess: hold D-pad left 1 s in MANUAL)");
        telemetry.addData("Robot turn rate (deg/s) / loop (ms)", "%.0f / %.0f", drive.getHeadingVelocityDegS(), turret.getLoopMs());
        telemetry.addLine("2. Y = auto-aim on/off, D-pad up/down = far/audience cell");
        telemetry.addLine("2. Right stick = trim (press = reset), Back = reset pose (on start spot)");
        telemetry.addLine("1+2. D-pad left/right = turn turret (manual mode only)");
        telemetry.addLine("1. Left joystick = robot direction");
        telemetry.addLine("1. Right joystick = turn robot");
        telemetry.addLine("1. A = reset field heading");
        telemetry.addLine("1. Share/Back = toggle field / robot relative");
        if (Drive.ENABLE_DRIVE_TO_TARGET) telemetry.addLine("1. △ hold = drive to target");
        telemetry.addData("Drive mode", drive.getMode());
        telemetry.addLine("1. ○ = intake");
        telemetry.addLine("1. □ = shooter");
        telemetry.addLine("1. R1 = transfer");
        telemetry.addLine("1. L1 = pollen holder (hold / release)");
        telemetry.addLine("2. R1 = select gain, hold L1 + D-pad up/down = change it");
        telemetry.addData("Pinpoint status", drive.getStatus());
        telemetry.addData("Raw heading (deg)", "%.1f", drive.getRawHeadingDegrees());
        telemetry.addData("Field heading (deg)", "%.1f", drive.getHeadingDegrees());
        telemetry.addData("Pose X / Y (in)", "%.1f / %.1f", drive.getXIn(), drive.getYIn());
        telemetry.addData("Shooter RPM", "%.0f", pollenShooter.getShooterRpm());
        telemetry.addData("Shooter target RPM", "%.0f", PollenShooter.SHOOTER_TARGET_RPM);
        telemetry.addData("Shooter power", "%.2f", pollenShooter.getPower());
        telemetry.addData("Tuning: selected", pollenShooter.getSelectedName());
        telemetry.addData("kF / kP / kI / kD", "%.6f / %.6f / %.6f / %.6f",
                pollenShooter.getGain(PollenShooter.F), pollenShooter.getGain(PollenShooter.P),
                pollenShooter.getGain(PollenShooter.I), pollenShooter.getGain(PollenShooter.D));
        telemetry.addData("Intake current (A)", "%.2f", intake.getCurrentAmps());
        telemetry.addData("Transfer", intake.isTransferRunning()
                ? (intake.isAutoTransfer() ? "ON (auto, intake current)" : "ON (manual)") : "off");
    }
}