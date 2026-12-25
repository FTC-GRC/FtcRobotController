package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import java.util.Locale;

@SuppressWarnings("unused")
@TeleOp(name = "BWLL", group = "At")
public class BetterWithoutLL extends OpMode {
    private final Control control = new Control();   // drive sticks, A and Back of gamepad 1
    private Drive drive;
    private PollenSystem pollen;
    private TurretServo turret;

    private Field.Alliance alliance = Field.Alliance.RED;
    private final ElapsedTime initTimer = new ElapsedTime();
    private boolean startPoseSet = false;
    private boolean last1R1 = false, last2A = false, last2Y = false, last2X = false, last2Back = false;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        drive  = new Drive(hardwareMap);
        pollen = new PollenSystem(hardwareMap);
        turret = new TurretServo(hardwareMap, alliance);
        initTimer.reset();
    }

    @Override
    public void init_loop() {
        Field.Alliance before = alliance;
        if (gamepad1.dpad_left  || gamepad2.dpad_left)  alliance = Field.Alliance.RED;
        if (gamepad1.dpad_right || gamepad2.dpad_right) alliance = Field.Alliance.BLUE;
        if (alliance != before) { startPoseSet = false; turret.setAlliance(alliance); }
        if (!startPoseSet && initTimer.seconds() > 0.5) { drive.setStartPose(alliance); startPoseSet = true; }
        drive.updateOdometryOnly();

        telemetry.addData("Alliance", "%s   (D-pad LEFT = red, RIGHT = blue)", alliance);
        telemetry.addLine("Robot on the START SPOT, shooter pointing FORWARD.");
        telemetry.addData("Pinpoint", drive.getStatus());
        telemetry.update();
    }

    @Override
    public void start() {
        if (!startPoseSet) { drive.setStartPose(alliance); startPoseSet = true; }
        pollen.start();
        pollen.setIntakeOn(true);
        pollen.setAutoTransfer(true);
        turret.start();
    }

    @Override
    public void loop() {
        control.update(gamepad1, gamepad2);
        drive.update(control);

        if (gamepad1.right_bumper && !last1R1) pollen.setIntakeOn(!pollen.isIntakeOn());
        last1R1 = gamepad1.right_bumper;
        boolean shoot = gamepad1.right_trigger > 0.5;
        boolean spitOut = gamepad1.left_bumper;

        if (gamepad2.a && !last2A) { pollen.setAutoTransfer(!pollen.isAutoTransfer()); buzz(); }
        if (gamepad2.x && !last2X) buzz();
        if (gamepad2.y && !last2Y) buzz();
        if (gamepad2.back && !last2Back) { drive.setStartPose(alliance); buzz(); }
        last2A = gamepad2.a; last2Y = gamepad2.y; last2X = gamepad2.x; last2Back = gamepad2.back;

        // L1 / R1 = the cell on your left / right. Red drives from x = 0 looking +x, so left = far from the audience;
        // blue looks the other way, so left = the audience side.
        boolean leftIsFar = alliance == Field.Alliance.RED;
        boolean far      = leftIsFar ? gamepad2.left_bumper  : gamepad2.right_bumper;
        boolean audience = leftIsFar ? gamepad2.right_bumper : gamepad2.left_bumper;
        // Hold G2 L2 = tuning mode: the D-pad tunes the shooter PIDF and does not move the turret
        boolean tuning = gamepad2.left_trigger > 0.5;
        pollen.flywheel.tune(tuning && gamepad2.dpad_right, tuning && gamepad2.dpad_up, tuning && gamepad2.dpad_down);
        double manual = tuning ? 0 : (gamepad2.dpad_left ? 1 : 0) - (gamepad2.dpad_right ? 1 : 0);
        // Aim where the robot will be AIM_LEAD_S from now, so the turret doesn't trail behind while driving
        double lead = TuningValues.AIM_LEAD_S;
        turret.update(gamepad2.y, far, audience, gamepad2.x, manual, control.trim, control.trimReset, alliance,
                drive.getXIn() + drive.getVelXIn() * lead, drive.getYIn() + drive.getVelYIn() * lead,
                drive.getHeadingRad() + drive.getTurnRateRad() * lead, drive.isPoseOk());

        pollen.update(shoot, turret.isReady(), spitOut, gamepad2.b);

        showTelemetry(shoot);
    }

    private void buzz() {
        gamepad1.rumble(200);
        gamepad2.rumble(200);
    }

    @Override
    public void stop() {
        pollen.stop();
    }

    private void showTelemetry(boolean shoot) {
        Flywheel f = pollen.flywheel;
        boolean leftIsFar = alliance == Field.Alliance.RED;
        String cell = turret.isTargetFar() == leftIsFar ? "LEFT" : "RIGHT";

        telemetry.addLine(String.format(Locale.US, "%s · %s cell · auto-aim %s · auto-transfer %s",
                alliance, cell, turret.isAutoAim() ? "ON" : "OFF", pollen.isAutoTransfer() ? "ON" : "OFF"));
        telemetry.addLine(String.format(Locale.US, "Balls %d / 4%s%s", pollen.getBallCount(),
                pollen.isFull() ? "  FULL" : "", pollen.isIntakeOn() ? "" : "  · INTAKE PAUSED (R1)"));
        telemetry.addLine(String.format(Locale.US, "Flywheel %.0f / %.0f rpm  %s", f.getRpm(), Flywheel.TARGET_RPM,
                f.isReady() ? "READY" : "spinning up"));
        telemetry.addLine(String.format(Locale.US, "PIDF (hold G2 L2): picked %s   kF %.6f  kP %.6f  kI %.6f  kD %.6f   power %.2f",
                f.getSelectedName(), f.getGain(Flywheel.F), f.getGain(Flywheel.P), f.getGain(Flywheel.I),
                f.getGain(Flywheel.D), f.getPower()));
        telemetry.addLine("Turret " + (turret.isReady() ? "on target" : "moving")
                + String.format(Locale.US, "  (trim %+.1f°)", turret.getTrimDeg()));
        telemetry.addLine(shoot ? "SHOOTING: " + pollen.getState() : "Shooter idle");
        telemetry.addLine(String.format(Locale.US, "Pose x %.1f  y %.1f  h %.0f°", drive.getXIn(), drive.getYIn(),
                Math.toDegrees(drive.getHeadingRad())));

        if (!drive.isPoseOk())  telemetry.addLine("! Odometry problem: " + drive.getStatus());
        if (turret.isUnwinding()) telemetry.addLine("! Turret is unwinding the cable (turning back the other way): shooting waits");
        if (turret.isClamped()) telemetry.addLine("! Aim is past the turret's cable limit: turn the robot");
        telemetry.update();
    }

    @SuppressWarnings("unused")
    @TeleOp(name = "New Bot Servo Tuner", group = "Test")
    public static class NewBotServoTuner extends OpMode {
        private final String[] names = {"PH", "PK", "PR"};
        private final double[] pos = {PollenSystem.GATE_CLOSED_POS, PollenSystem.KICK_REST_POS, TurretServo.FORWARD_POS};
        private final boolean[] enabled = new boolean[3];
        private ServoImplEx[] servos;
        private DcMotorEx intake;
        private DistanceSensor pd;
        private int sel = 0;
        private boolean lastL, lastR, lastUp, lastDown, lastLb, lastRb, lastA, lastB, lastY, intakeOn, far;
        private final ElapsedTime moveTimer = new ElapsedTime();

        @Override
        public void init() {
            servos = new ServoImplEx[names.length];
            for (int i = 0; i < names.length; i++) {
                servos[i] = hardwareMap.get(ServoImplEx.class, names[i]);
                servos[i].setPwmRange(new PwmControl.PwmRange(500, 2500));
            }
            servos[2].setDirection(TurretServo.DIRECTION);
            intake = hardwareMap.get(DcMotorEx.class, "IN");
            intake.setDirection(DcMotorSimple.Direction.REVERSE);
            pd = hardwareMap.get(DistanceSensor.class, "PD");
        }

        @Override
        public void loop() {
            if (gamepad1.dpad_left && !lastL)  sel = (sel + names.length - 1) % names.length;
            if (gamepad1.dpad_right && !lastR) sel = (sel + 1) % names.length;
            double step = 0;
            if (gamepad1.dpad_up && !lastUp)      step = 0.01;
            if (gamepad1.dpad_down && !lastDown)  step = -0.01;
            if (gamepad1.right_bumper && !lastRb) step = 0.05;
            if (gamepad1.left_bumper && !lastLb)  step = -0.05;
            pos[sel] = Range.clip(pos[sel] + step, 0, 1);
            if (gamepad1.a && !lastA) enabled[sel] = true;
            if (gamepad1.y && !lastY && sel == 2) {
                far = !far;
                pos[2] = TurretServo.toPosition(far ? 180 : 0);
                moveTimer.reset();
            }
            if (gamepad1.b && !lastB) { intakeOn = !intakeOn; intake.setPower(intakeOn ? 1 : 0); }
            lastL = gamepad1.dpad_left; lastR = gamepad1.dpad_right; lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
            lastLb = gamepad1.left_bumper; lastRb = gamepad1.right_bumper; lastA = gamepad1.a; lastB = gamepad1.b; lastY = gamepad1.y;

            for (int i = 0; i < names.length; i++) if (enabled[i]) servos[i].setPosition(pos[i]);

            telemetry.addData("Selected", names[sel] + (enabled[sel] ? "" : "  (press A to enable)"));
            for (int i = 0; i < names.length; i++)
                telemetry.addData(names[i], "%.3f%s", pos[i], enabled[i] ? "" : " (off)");
            telemetry.addLine("Photo this and send it to Claude. In TuningValues:");
            telemetry.addLine("  PH -> GATE_CLOSED_POS / GATE_OPEN_POS (now " + TuningValues.GATE_CLOSED_POS + " / " + TuningValues.GATE_OPEN_POS + ")");
            telemetry.addLine("  PK -> KICK_REST_POS / KICK_UP_POS (now " + TuningValues.KICK_REST_POS + " / " + TuningValues.KICK_UP_POS + ")");
            telemetry.addLine("  PR -> TURRET_FORWARD_POS (now " + TuningValues.TURRET_FORWARD_POS + ")");
            telemetry.addData("PR as turret angle (deg)", "%.1f", (pos[2] - TurretServo.FORWARD_POS) * TurretServo.DEG_PER_SERVO_RANGE);
            telemetry.addData("Since last Y jump (s)", "%.2f", moveTimer.seconds());
            telemetry.addData("Intake current (A)", "%.2f %s", intake.getCurrent(CurrentUnit.AMPS), intakeOn ? "(on)" : "(off)");
            telemetry.addData("PD distance (mm)", "%.0f", pd.getDistance(DistanceUnit.MM));
            telemetry.update();
        }

        @Override
        public void stop() { intake.setPower(0); }
    }
}

final class TuningValues {
    private TuningValues() {}

    static final double GATE_CLOSED_POS = 1.0;     // arm blocks the ball (tuned on the robot in BWLL, 2026-12-04)
    static final double GATE_OPEN_POS   = 0.5;     // arm out of the way (tuned on the robot in BWLL, 2026-12-04)
    static final double GATE_MOVE_S     = 0.2;     // time the arm needs to open or close

    static final double KICK_REST_POS = 0.5;       // TUNE: paddle down. Mount the paddle at rest with the servo at 0.5
    static final double KICK_UP_POS   = 0.20;      // TUNE: paddle up (~80 deg; or 0.80 the other way). Never past the bridge in plank 2
    static final double KICK_UP_S     = 0.3;       // time the paddle needs to go up
    static final double KICK_DOWN_S   = 0.3;       // ...and down

    static final double TURRET_FORWARD_POS = 0.5;  // TUNE: servo number where the shooter points straight forward
    static final double TURRET_MIN_DEG = -180.0;   // TUNE: cable limit to the right
    static final double TURRET_MAX_DEG = 180.0;    // TUNE: cable limit to the left
    /** Cable unwinding: when the aim passes the back of the robot (past a cable limit), the turret first STAYS at the
     *  limit for this many degrees, and only then turns back around the other way. Stops it swinging 360 deg back and forth
     *  when the aim hovers right behind the robot. Larger = fewer unwinds, but longer without a good shot there. */
    static final double TURRET_UNWIND_HYST_DEG = 10.0;
    /** The turret picks the target cell by itself from where the robot is: on the audience half of the field it aims at the
     *  audience cell, on the far half at the far cell. Driver 2's buttons still override until the robot crosses to the
     *  other half. */
    static final boolean AUTO_CELL_SWITCH = true;
    static final boolean AUTO_CELL_OPPOSITE = false;   // true = aim at the cell on the OTHER half than the robot
    static final double AUTO_CELL_HYST_IN = 6.0;       // robot must be this far past the centre line (y = 72) before it switches
    static final double TURRET_DEG_PER_S = 200.0;  // MEASURE: Servo Tuner, Y jumps 0 -> 180 deg; 180 / seconds it took
    static final double TURRET_SETTLE_S = 0.15;    // extra wait after the turret "arrives", before shooting
    static final boolean TURRET_REVERSED = false;  // set true if +deg turns the turret RIGHT instead of left
    /** Auto-aim aims this far ahead (pose + speed x time), so the turret doesn't trail while driving (BWLL, 2026-12-09).
     *  Still lags while moving -> raise. Overshoots when the robot stops -> lower. */
    static final double AIM_LEAD_S = 0.15;

    static final double SHOOTER_RPM = 3200;        // Eva 2026-12-09 (BWLL)
    static final double SHOOTER_KF = 0.00051;      // gains from the old robot; find better ones in the Flywheel Tuner
    static final double SHOOTER_KP = 0.0005;
    static final double SHOOTER_KI = 0.0;
    static final double SHOOTER_KD = 0.0;
    /** false = a volley never waits for the rpm (Eva: all 4 out quickly). true = pause the feed when rpm sags 8%. */
    static final boolean VOLLEY_WAIT_FOR_RPM = false;

    static final double BALL_MARGIN_A  = 0.35;     // TUNE: intake current this much above normal = a ball came in
    static final double FULL_DISTANCE_MM = 60;     // TUNE: "PD" sees something closer than this = ball 4 is there
    static final double FULL_DELAY_S   = 0.5;      // ball 4 seen this long -> intake reverses
    static final double TRANSFER_RUN_S = 1.5;      // transfer runs this long after each ball
}

class Field {
    enum Alliance { RED, BLUE }

    static final double SIZE_IN = 144.0;

    static final double RED_HIVE_X       = 59.25;
    static final double CELL_AUDIENCE_Y  = 72.0 - (42.9 / 2 - 6.0);   // 56.55
    static final double CELL_FAR_Y       = 72.0 + (42.9 / 2 - 6.0);   // 87.45

    static final double ROBOT_BACK_TO_CENTRE_IN = 188.5 / 25.4;   // CAD: back C-channel y 180.5, drivetrain centre y -8.0 -> 7.42 in
    static final double RED_START_X  = ROBOT_BACK_TO_CENTRE_IN;
    // Eva 2026-12: the robot is always placed STRAIGHT in front of the HIVE (on its centre line, y = 72), back against the wall.
    // If it stands further from the wall, change RED_START_X as well.
    static final double RED_START_Y  = 72.0;
    static final double RED_START_HEADING_DEG = 0;               // facing +x (toward the HIVEs)

    static double driverHeadingDeg(Alliance a) { return a == Alliance.RED ? 0 : 180; }

    static double startX(Alliance a)          { return a == Alliance.RED ? RED_START_X : SIZE_IN - RED_START_X; }
    static double startY(Alliance a)          { return a == Alliance.RED ? RED_START_Y : SIZE_IN - RED_START_Y; }
    static double startHeadingDeg(Alliance a) { return a == Alliance.RED ? RED_START_HEADING_DEG : RED_START_HEADING_DEG + 180; }

    static double cellX(Alliance a)               { return a == Alliance.RED ? RED_HIVE_X : SIZE_IN - RED_HIVE_X; }
    static double cellY(boolean far) {
        return far ? CELL_FAR_Y : CELL_AUDIENCE_Y;
    }
    static boolean startCellIsFar(Alliance a) { return a == Alliance.BLUE; }
}

class TurretServo {
    static final double SERVO_RANGE_DEG = 320.0;                                 // as programmed in the Swyft programmer
    static final double DEG_PER_SERVO_RANGE = SERVO_RANGE_DEG * 70.0 / 59.0;    // 379.7 turret deg for servo 0..1
    static final Servo.Direction DIRECTION = TuningValues.TURRET_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD;
    // Servo position where the shooter points straight forward. Mesh the gears with PR at 0.5 and the shooter
    // forward; whatever is left over (less than one tooth) you find with the Servo Tuner and put here.
    static final double FORWARD_POS = TuningValues.TURRET_FORWARD_POS;
    static final double MIN_DEG = TuningValues.TURRET_MIN_DEG, MAX_DEG = TuningValues.TURRET_MAX_DEG;  // cable limits (mechanical +/-189.8)

    static final double TURRET_DEG_PER_S = TuningValues.TURRET_DEG_PER_S;
    static final double SETTLE_S = TuningValues.TURRET_SETTLE_S;   // extra wait after the estimate says "arrived"
    static final double UNWIND_HYST_DEG = TuningValues.TURRET_UNWIND_HYST_DEG;
    static final double AIM_TOL_DEG = 2.0;          // to shoot: command within this of the aim (not stuck at a limit)

    static final double MANUAL_DEG_S = 120.0;
    static final double TRIM_RATE_DEG_S = 20.0;
    static final double MAX_TRIM_DEG = 15.0;

    static final double TURRET_OFFSET_FORWARD_IN = -54.55 / 25.4;
    static final double TURRET_OFFSET_LEFT_IN = 0.0;

    private final ServoImplEx servo;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private boolean started = false, autoAim = true, targetFar;
    private boolean lastToggle = false, lastFar = false, lastAudience = false, lastFlip = false, arrived = false;
    private double cmdDeg = 0, estDeg = 0, trimDeg = 0;
    private boolean clamped = false, unwinding = false;
    private int lastZone = 0;   // -1 = audience half, +1 = far half, 0 = not decided yet

    TurretServo(HardwareMap hw, Field.Alliance alliance) {
        servo = hw.get(ServoImplEx.class, "PR");
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        servo.setDirection(DIRECTION);
        targetFar = Field.startCellIsFar(alliance);
    }

    void setAlliance(Field.Alliance alliance) { targetFar = Field.startCellIsFar(alliance); lastZone = 0; }

    void start() {
        cmdDeg = 0;
        estDeg = 0;
        servo.setPosition(toPosition(cmdDeg));
        started = true;
        timer.reset();
    }

    static double toPosition(double turretDeg) { return Range.clip(FORWARD_POS + turretDeg / DEG_PER_SERVO_RANGE, 0, 1); }

    void update(boolean autoAimToggle, boolean cellFar, boolean cellAudience, boolean flipTarget, double manual, double trimStick,
                boolean trimReset, Field.Alliance alliance, double xIn, double yIn, double headingRad, boolean poseOk) {
        double dt = Range.clip(timer.seconds(), 1e-3, 0.1);
        timer.reset();

        if (TuningValues.AUTO_CELL_SWITCH && poseOk) {
            double mid = Field.SIZE_IN / 2;
            int zone = yIn > mid + TuningValues.AUTO_CELL_HYST_IN ? 1 : (yIn < mid - TuningValues.AUTO_CELL_HYST_IN ? -1 : 0);
            if (zone != 0 && zone != lastZone) {
                targetFar = (zone > 0) != TuningValues.AUTO_CELL_OPPOSITE;
                lastZone = zone;
            }
        }
        if (autoAimToggle && !lastToggle) autoAim = !autoAim;
        if (cellFar && !lastFar) targetFar = true;
        if (cellAudience && !lastAudience) targetFar = false;
        lastToggle = autoAimToggle; lastFar = cellFar; lastAudience = cellAudience;
        if (flipTarget && !lastFlip) targetFar = !targetFar;
        lastFlip = flipTarget;
        trimDeg = Range.clip(trimDeg - trimStick * TRIM_RATE_DEG_S * dt, -MAX_TRIM_DEG, MAX_TRIM_DEG);
        if (trimReset) trimDeg = 0;

        // Aim (always computed, so it can be checked on telemetry in manual mode)
        double cos = Math.cos(headingRad), sin = Math.sin(headingRad);
        double tx = xIn + TURRET_OFFSET_FORWARD_IN * cos - TURRET_OFFSET_LEFT_IN * sin;
        double ty = yIn + TURRET_OFFSET_FORWARD_IN * sin + TURRET_OFFSET_LEFT_IN * cos;
        double dx = Field.cellX(alliance) - tx;
        double dy = Field.cellY(targetFar) - ty;
        double aimDeg = wrapDeg(Math.toDegrees(Math.atan2(dy, dx) - headingRad) + trimDeg);

        double before = cmdDeg;
        if (autoAim && poseOk) {
            cmdDeg = chooseWithinLimits(aimDeg, cmdDeg);
            clamped = Math.abs(wrapDeg(cmdDeg - aimDeg)) > AIM_TOL_DEG;
        } else {
            cmdDeg = Range.clip(cmdDeg + manual * MANUAL_DEG_S * dt, MIN_DEG, MAX_DEG);
            clamped = false;
        }
        if (Math.abs(cmdDeg - before) > 180) unwinding = true;
        if (!started) return;
        servo.setPosition(toPosition(cmdDeg));

        // Where is the turret really? Move the estimate toward the command at the measured speed.
        double step = TURRET_DEG_PER_S * dt;
        estDeg += Range.clip(cmdDeg - estDeg, -step, step);
        boolean atCmd = Math.abs(cmdDeg - estDeg) < 0.5;
        if (atCmd && !arrived) settleTimer.reset();
        arrived = atCmd;
        if (arrived) unwinding = false;
        if (Math.abs(cmdDeg - before) > 0.5) settleTimer.reset();
    }

    boolean isReady() {
        if (!started || !arrived || unwinding || settleTimer.seconds() < SETTLE_S) return false;
        return !autoAim || !clamped;
    }

    static double chooseWithinLimits(double aim, double current) {
        double best = Double.NaN;
        for (int k = -1; k <= 1; k++) {
            double c = aim + 360.0 * k;
            if (c < MIN_DEG || c > MAX_DEG) continue;
            if (Double.isNaN(best) || Math.abs(c - current) < Math.abs(best - current)) best = c;
        }
        if (Double.isNaN(best)) {
            return Math.abs(wrapDeg(aim - MIN_DEG)) < Math.abs(wrapDeg(aim - MAX_DEG)) ? MIN_DEG : MAX_DEG;
        }
        if (Math.abs(best - current) > 180) {
            for (int k = -1; k <= 1; k++) {
                double c = aim + 360.0 * k;
                if ((c > MAX_DEG && c <= MAX_DEG + UNWIND_HYST_DEG) || (c < MIN_DEG && c >= MIN_DEG - UNWIND_HYST_DEG)) {
                    return Range.clip(c, MIN_DEG, MAX_DEG);
                }
            }
        }
        return best;
    }

    static double wrapDeg(double d) {
        d = d % 360.0;
        if (d > 180) d -= 360;
        if (d <= -180) d += 360;
        return d;
    }

    boolean isAutoAim()    { return autoAim; }
    boolean isTargetFar()  { return targetFar; }
    double getTrimDeg()    { return trimDeg; }
    boolean isClamped()    { return clamped; }
    boolean isUnwinding()  { return unwinding; }
}

class PollenSystem {
    static final double INRUSH_S = 0.3;               // ignore the start-up current spike
    static final double BASELINE_S = 0.5;             // then average this long = the no-ball current
    static final double BALL_MARGIN_A = TuningValues.BALL_MARGIN_A;   // this much above the baseline = a ball
    static final double BALL_HOLD_S = 0.06;           // ...for at least this long (one noisy reading isn't a ball)
    static final double BASELINE_TRACK_TAU_S = 3.0;  // the baseline follows slow changes (battery sag)
    static final double CURRENT_SMOOTHING = 0.5;      // 0..1, smoothing of the current reading per loop
    static final double TRANSFER_RUN_S = TuningValues.TRANSFER_RUN_S; // transfer runs this long after each detected ball
    static final double INTAKE_REVERSE_POWER = -1.0;  // when full

    static final double FULL_DISTANCE_MM = TuningValues.FULL_DISTANCE_MM; // closer than this = ball 4 is there
    static final double FULL_DELAY_S = TuningValues.FULL_DELAY_S;     // wait this long before reversing the intake
    static final double DROPOUT_S = 0.15;             // a "no ball" reading shorter than this is ignored
    static final int MAX_BALLS = 4;

    static final double GATE_CLOSED_POS = TuningValues.GATE_CLOSED_POS;
    static final double GATE_OPEN_POS   = TuningValues.GATE_OPEN_POS;
    static final double GATE_MOVE_S     = TuningValues.GATE_MOVE_S;
    static final double KICK_REST_POS   = TuningValues.KICK_REST_POS;
    static final double KICK_UP_POS     = TuningValues.KICK_UP_POS;
    static final double KICK_UP_S       = TuningValues.KICK_UP_S;
    static final double KICK_DOWN_S     = TuningValues.KICK_DOWN_S;

    static final double NO_SHOT_KICK_S = 0.7;         // transfer running this long without a shot -> kick
    static final double EMPTY_AFTER_KICK_S = 0.6;     // no shot this long after a kick -> robot is empty
    static final double CLEAR_REVERSE_S = 0.15;       // on release: transfer backwards this long before closing
    static final double CLEAR_REVERSE_POWER = -0.5;

    enum Shot { IDLE, WAIT_READY, OPENING, FEEDING, KICK_UP, KICK_DOWN, EMPTY, CLEARING, CLOSING }

    private final DcMotorEx intake;
    private final DcMotor transfer;
    private final ServoImplEx gate, kicker;
    private final DistanceSensor pd;
    final Flywheel flywheel;

    // Commands (set by TeleOp or Auto)
    private boolean intakeOn = false, autoTransferEnabled = true;

    // Intake state
    private double intakePower = 0, amps = 0, baselineAmps = 0, baselineSum = 0;
    private int baselineN = 0;
    private boolean baselineValid = false, measuring = false, ballLatched = false, above = false;
    private final ElapsedTime sinceIntakeChange = new ElapsedTime();
    private final ElapsedTime aboveTimer = new ElapsedTime();
    private final ElapsedTime transferTimer = new ElapsedTime();
    private boolean autoTransfer = false;

    // Sensor state
    private boolean seen = false, full = false;
    private final ElapsedTime seenTimer = new ElapsedTime();
    private final ElapsedTime lastSeenTimer = new ElapsedTime();

    // Shooting state
    private Shot state = Shot.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private double noShotS = 0;
    private boolean afterKick = false, paused = false, started = false;
    private int ballCount = 0;
    private double transferPower = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    PollenSystem(HardwareMap hw) {
        intake   = hw.get(DcMotorEx.class, "IN");
        transfer = hw.get(DcMotor.class, "RT");
        gate     = hw.get(ServoImplEx.class, "PH");
        kicker   = hw.get(ServoImplEx.class, "PK");
        pd       = hw.get(DistanceSensor.class, "PD");
        flywheel = new Flywheel(hw);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        gate.setPwmRange(new PwmControl.PwmRange(500, 2500));
        kicker.setPwmRange(new PwmControl.PwmRange(500, 2500));
    }

    void start() {
        gate.setPosition(GATE_CLOSED_POS);
        kicker.setPosition(KICK_REST_POS);
        started = true;
        loopTimer.reset();
    }

    void setIntakeOn(boolean on)         { intakeOn = on; }
    void setAutoTransfer(boolean on)     { autoTransferEnabled = on; }
    boolean isAutoTransfer()             { return autoTransferEnabled; }
    boolean isIntakeOn()                 { return intakeOn; }

    void update(boolean shootHeld, boolean turretReady, boolean reverseIntakeHeld, boolean reverseTransferHeld) {
        double dt = Range.clip(loopTimer.seconds(), 1e-3, 0.1);
        loopTimer.reset();
        if (!started) return;

        flywheel.update(dt);
        boolean shot = flywheel.pollShot();
        boolean shooting = state == Shot.FEEDING || state == Shot.KICK_UP || state == Shot.KICK_DOWN || state == Shot.EMPTY;
        if (shot && shooting) {
            ballCount = Math.max(0, ballCount - 1);
        }

        updateSensor();
        boolean newBall = updateIntake(dt, reverseIntakeHeld);
        updateShooting(dt, shootHeld, turretReady, shot && shooting, newBall);

        if (state.ordinal() < Shot.OPENING.ordinal()) {
            if (reverseTransferHeld)       transferPower = -1;
            else if (full)                 transferPower = 0;
            else if (!autoTransferEnabled) transferPower = intakePower > 0 ? 1 : 0;
            else if (autoTransfer)         transferPower = 1;
            else                           transferPower = 0;
        }
        transfer.setPower(transferPower);
    }

    private boolean updateIntake(double dt, boolean reverseHeld) {
        double want;
        if (reverseHeld)                         want = -1.0;
        else if (!intakeOn)                      want = 0.0;
        else if (isVolley())                     want = 0.0;
        else if (full)                           want = INTAKE_REVERSE_POWER;
        else                                     want = 1.0;
        if (want != intakePower) {
            intakePower = want;
            intake.setPower(want);
            sinceIntakeChange.reset();
            baselineSum = 0;
            baselineN = 0;
            measuring = want == 1.0;
            above = false;
            ballLatched = false;
        }

        double raw = intake.getCurrent(CurrentUnit.AMPS);
        amps += CURRENT_SMOOTHING * (raw - amps);

        if (!intakeOn) autoTransfer = false;
        if (autoTransfer && transferTimer.seconds() >= TRANSFER_RUN_S) autoTransfer = false;

        if (intakePower != 1.0 || sinceIntakeChange.seconds() < INRUSH_S) return false;

        double threshold = baselineAmps + BALL_MARGIN_A;
        if (measuring) {
            if (!baselineValid || amps < threshold) { baselineSum += amps; baselineN++; }
            if (sinceIntakeChange.seconds() >= INRUSH_S + BASELINE_S && baselineN > 0) {
                baselineAmps = baselineSum / baselineN;
                baselineValid = true;
                measuring = false;
            }
        }
        if (!baselineValid) return false;

        threshold = baselineAmps + BALL_MARGIN_A;
        boolean newBall = false;
        if (amps > threshold) {
            if (!above) { above = true; aboveTimer.reset(); }
            if (!ballLatched && aboveTimer.seconds() >= BALL_HOLD_S) {
                ballLatched = true;
                newBall = true;
                ballCount = Math.min(MAX_BALLS, ballCount + 1);
                autoTransfer = true;
                transferTimer.reset();
            }
        } else {
            above = false;
            if (amps < baselineAmps + BALL_MARGIN_A / 2) {
                ballLatched = false;
                if (!measuring) baselineAmps += (amps - baselineAmps) * dt / BASELINE_TRACK_TAU_S;
            }
        }
        return newBall;
    }

    private void updateSensor() {
        double distMm = pd.getDistance(DistanceUnit.MM);
        boolean now = distMm < FULL_DISTANCE_MM;
        if (now) lastSeenTimer.reset();
        boolean present = now || (seen && lastSeenTimer.seconds() < DROPOUT_S);
        if (present && !seen) seenTimer.reset();
        seen = present;
        full = seen && seenTimer.seconds() >= FULL_DELAY_S;
        if (full) ballCount = MAX_BALLS;
    }

    private void enter(Shot s) { state = s; stateTimer.reset(); }

    boolean isVolley() { return state.ordinal() >= Shot.OPENING.ordinal(); }

    private void updateShooting(double dt, boolean held, boolean turretReady, boolean shot, boolean newBall) {
        double t = stateTimer.seconds();
        switch (state) {
            case IDLE:
                if (held) enter(Shot.WAIT_READY);
                break;
            case WAIT_READY:
                if (!held) { enter(Shot.IDLE); break; }
                if (flywheel.isReady() && turretReady) {
                    gate.setPosition(GATE_OPEN_POS);
                    enter(Shot.OPENING);
                }
                break;
            case OPENING:
                setShootTransfer(0);
                if (!held) { enter(Shot.CLEARING); break; }
                if (t >= GATE_MOVE_S) { enter(Shot.FEEDING); noShotS = 0; afterKick = false; paused = false; }
                break;
            case FEEDING:
                if (!held) { enter(Shot.CLEARING); break; }
                if (shot) { noShotS = 0; afterKick = false; }
                if (!TuningValues.VOLLEY_WAIT_FOR_RPM) paused = false;
                else if (flywheel.isSagging()) paused = true;
                else if (flywheel.isReady()) paused = false;
                setShootTransfer(paused ? 0 : 1);
                if (!paused) noShotS += dt;
                if (afterKick && noShotS >= EMPTY_AFTER_KICK_S) { ballCount = 0; enter(Shot.EMPTY); break; }
                if (!afterKick && noShotS >= NO_SHOT_KICK_S) {
                    kicker.setPosition(KICK_UP_POS);
                    enter(Shot.KICK_UP);
                }
                break;
            case KICK_UP:
                setShootTransfer(1);
                if (t >= KICK_UP_S) { kicker.setPosition(KICK_REST_POS); enter(Shot.KICK_DOWN); }
                break;
            case KICK_DOWN:
                setShootTransfer(1);
                if (t >= KICK_DOWN_S) {
                    if (!held) enter(Shot.CLEARING);
                    else { enter(Shot.FEEDING); noShotS = 0; afterKick = true; }
                }
                break;
            case EMPTY:
                setShootTransfer(0);
                if (!held) { enter(Shot.CLEARING); break; }
                if (newBall || seen) { enter(Shot.FEEDING); noShotS = 0; afterKick = false; }
                break;
            case CLEARING:
                setShootTransfer(CLEAR_REVERSE_POWER);
                if (t >= CLEAR_REVERSE_S) { gate.setPosition(GATE_CLOSED_POS); enter(Shot.CLOSING); }
                break;
            case CLOSING:
                setShootTransfer(0);
                if (t >= GATE_MOVE_S) enter(Shot.IDLE);
                break;
        }
    }

    private void setShootTransfer(double p) { transferPower = p; }

    void stop() {
        intake.setPower(0);
        transfer.setPower(0);
        flywheel.stop();
    }

    Shot getState()          { return state; }
    int getBallCount()       { return ballCount; }
    boolean isFull()         { return full; }
}

class Flywheel {
    static final double TARGET_RPM = TuningValues.SHOOTER_RPM;
    static final double CPR = 28;
    static final double READY_FRAC = 0.03;     // within 3% of target = ready to shoot
    static final double SAG_FRAC = 0.08;       // more than 8% below target = pause the feed (volleys)
    static final double DIP_ARM_FRAC = 0.04;   // shot detection re-arms once back within 4%...
    static final double DIP_FRAC = 0.06;       // ...and a drop of more than 6% counts as one shot. TUNE on the robot.

    static final int F = 0, P = 1, I = 2, D = 3;
    static final String[] NAMES = {"kF", "kP", "kI", "kD"};
    static final double[] STEPS = {0.00001, 0.0001, 0.000001, 0.00001};
    private final double[] gains = {TuningValues.SHOOTER_KF, TuningValues.SHOOTER_KP,
            TuningValues.SHOOTER_KI, TuningValues.SHOOTER_KD};
    private int selected = F;
    private boolean lastNext = false, lastUp = false, lastDown = false;

    private final DcMotorEx motor;
    private double integral = 0, lastMeasured = 0, power = 0, rpm = 0;
    private boolean dipArmed = false, shotEvent = false;

    Flywheel(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, "PS");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    void update(double dt) {
        double measured = motor.getVelocity();
        rpm = measured * 60.0 / CPR;
        double target = TARGET_RPM * CPR / 60.0;
        double error = target - measured;
        integral += error * dt;
        if (gains[I] > 0) {
            double limit = 0.3 / gains[I];
            integral = Range.clip(integral, -limit, limit);
        }
        double derivative = -(measured - lastMeasured) / dt;
        power = Range.clip(gains[F] * target + gains[P] * error + gains[I] * integral + gains[D] * derivative, 0, 1);
        motor.setPower(power);
        lastMeasured = measured;

        if (rpm >= TARGET_RPM * (1 - DIP_ARM_FRAC)) dipArmed = true;
        else if (dipArmed && rpm < TARGET_RPM * (1 - DIP_FRAC)) { dipArmed = false; shotEvent = true; }
    }

    boolean pollShot() { boolean s = shotEvent; shotEvent = false; return s; }

    boolean isReady()   { return Math.abs(rpm - TARGET_RPM) <= TARGET_RPM * READY_FRAC; }
    boolean isSagging() { return rpm < TARGET_RPM * (1 - SAG_FRAC); }

    void tune(boolean next, boolean up, boolean down) {
        if (next && !lastNext) selected = (selected + 1) % gains.length;
        if (up && !lastUp)     gains[selected] += STEPS[selected];
        if (down && !lastDown) gains[selected] = Math.max(0, gains[selected] - STEPS[selected]);
        lastNext = next; lastUp = up; lastDown = down;
    }

    void stop() { motor.setPower(0); }

    double getRpm()           { return rpm; }
    double getPower()         { return power; }
    String getSelectedName()  { return NAMES[selected]; }
    double getGain(int i)     { return gains[i]; }
}

class Control {
    static final double DEADBAND = 0.02;
    static final double TURN_SCALE = 0.80;
    double forward, right, rotate;
    boolean resetYaw;         // G1 A: field heading = 0
    boolean driveModeToggle;  // G1 Share/Back: field-relative <-> robot-relative
    double  trim;             // G2 right stick x: aim trim (right = aim more to the right)
    boolean trimReset;        // G2 right stick button: trim back to 0

    void update(Gamepad g, Gamepad g2) {
        forward = deadband(-g.left_stick_y);
        right   = deadband(g.left_stick_x);
        rotate  = deadband(g.right_stick_x) * TURN_SCALE;
        resetYaw        = g.a;
        driveModeToggle = g.back;
        trim            = deadband(g2.right_stick_x);
        trimReset       = g2.right_stick_button;
    }

    private double deadband(double value) {
        if (Math.abs(value) < DEADBAND) return 0;
        double scaled = (Math.abs(value) - DEADBAND) / (1.0 - DEADBAND);
        return Math.signum(value) * scaled * scaled;
    }
}

class Drive {
    static final double HEADING_SIGN = 1.0;                // -1.0 if field-relative feels mirrored

    private final DcMotor frontLeft, frontRight, rearLeft, rearRight;
    private final GoBildaPinpointDriver odo;
    private double headingOffsetRad = 0;

    private boolean fieldRelative = true;
    private boolean lastToggle = false;

    Drive(HardwareMap hardwareMap) {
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

        odo.setOffsets(0.0, 32.0, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED);
        odo.resetPosAndIMU();
    }

    void setStartPose(Field.Alliance alliance) {
        double x = Field.startX(alliance), y = Field.startY(alliance);
        double h = Math.toRadians(Field.startHeadingDeg(alliance));
        odo.setPosition(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, h));
        headingOffsetRad = Math.toRadians(Field.driverHeadingDeg(alliance));
    }

    void updateOdometryOnly() { odo.update(); }

    double getXIn()        { return odo.getPosition().getX(DistanceUnit.INCH); }
    double getYIn()        { return odo.getPosition().getY(DistanceUnit.INCH); }
    double getHeadingRad() { return odo.getPosition().getHeading(AngleUnit.RADIANS); }
    double getVelXIn()     { return odo.getVelX(DistanceUnit.INCH); }
    double getVelYIn()     { return odo.getVelY(DistanceUnit.INCH); }
    double getTurnRateRad(){ return odo.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS); }
    boolean isPoseOk()     { return odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY; }
    String getStatus()     { return odo.getDeviceStatus().toString(); }

    void update(Control c) {
        if (c.driveModeToggle && !lastToggle) fieldRelative = !fieldRelative;
        lastToggle = c.driveModeToggle;

        odo.update();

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
}