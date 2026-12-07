package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * TeleOp for the NEW robot (turret on a position servo, gate arm, kicker, 4th-ball sensor).
 * The old "BWLL" TeleOp stays for the old robot.
 *
 * Gamepad 1                                   Gamepad 2
 *   left stick   drive                          Y          auto-aim on/off (starts ON)
 *   right stick  turn                           D-pad up/down  far / audience cell
 *   A            reset field heading            D-pad left/right  turn turret (manual mode)
 *   Back/Share   field / robot relative         right stick  aim trim (press = reset)
 *   B            intake on/off                  Back         reset pose (robot on the start spot)
 *   X            flywheel on/off (starts ON)    A (hold)     intake backwards
 *   RIGHT TRIGGER (hold)  SHOOT                 B (hold)     transfer backwards
 *   R1           transfer on/off (manual)       R1           select flywheel gain
 *   D-pad down   intake + manual transfer off   L1 + D-pad up/down  change that gain
 *   D-pad left/right  turn turret (manual mode)
 */
@TeleOp(name = "New Bot", group = "At")
public class NewBotTeleOp extends OpMode {
    private final Control control = new Control();   // drive sticks/buttons (shared with BWLL)
    private Drive drive;
    private PollenSystem pollen;
    private TurretServo turret;

    private Field.Alliance alliance = Field.Alliance.RED;
    private final ElapsedTime initTimer = new ElapsedTime();
    private boolean startPoseSet = false;
    private boolean lastB = false, lastX = false, lastR1 = false;

    @Override
    public void init() {
        // Read all motor encoders of a hub in one go: faster loop, so shot dips are easier to catch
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

        telemetry.addLine("INIT: D-pad LEFT = RED, D-pad RIGHT = BLUE");
        telemetry.addData("Alliance", alliance);
        telemetry.addLine("Robot on the START SPOT, shooter pointing FORWARD. Nothing moves until START.");
        telemetry.addData("Pinpoint", drive.getStatus());
        telemetry.addData("Pose X / Y (in) / heading", "%.1f / %.1f / %.1f",
                drive.getXIn(), drive.getYIn(), Math.toDegrees(drive.getHeadingRad()));
        telemetry.update();
    }

    @Override
    public void start() {
        if (!startPoseSet) { drive.setStartPose(alliance); startPoseSet = true; }
        drive.start();
        pollen.start();
        turret.start();
    }

    @Override
    public void loop() {
        control.update(gamepad1, gamepad2);
        if (control.resetPose) drive.setStartPose(alliance);
        drive.update(control);

        // Gamepad 1 toggles
        if (gamepad1.b && !lastB) pollen.setIntakeOn(!pollen.isIntakeOn());
        if (gamepad1.x && !lastX) pollen.setFlywheelOn(!pollen.isFlywheelOn());
        if (gamepad1.right_bumper && !lastR1) pollen.setManualTransfer(!pollen.isManualTransfer());
        if (gamepad1.dpad_down) { pollen.setIntakeOn(false); pollen.setManualTransfer(false); }
        lastB = gamepad1.b; lastX = gamepad1.x; lastR1 = gamepad1.right_bumper;
        pollen.flywheel.tune(gamepad2.right_bumper, gamepad2.left_bumper && gamepad2.dpad_up,
                gamepad2.left_bumper && gamepad2.dpad_down);

        double manual = (control.turretLeft ? 1 : 0) - (control.turretRight ? 1 : 0);
        turret.update(gamepad2.y, control.cellFar, control.cellAudience, manual, control.trim, control.trimReset,
                alliance, drive.getXIn(), drive.getYIn(), drive.getHeadingRad(), drive.isPoseOk());

        boolean shoot = gamepad1.right_trigger > 0.5;
        pollen.update(shoot, turret.isReady(), gamepad2.a, gamepad2.b);

        showTelemetry(shoot);
    }

    @Override
    public void stop() {
        pollen.stop();
    }

    private void showTelemetry(boolean shoot) {
        Flywheel f = pollen.flywheel;
        telemetry.addData("Alliance / drive", "%s / %s", alliance, drive.getMode());
        telemetry.addData("SHOOT", "%s%s", pollen.getState(), shoot ? " (trigger held)" : "");
        telemetry.addData("Balls (estimate) / full / shots", "%d / %s / %d",
                pollen.getBallCount(), pollen.isFull() ? "FULL" : "no", pollen.getShots());
        telemetry.addData("Flywheel rpm / target / ready", "%.0f / %.0f / %s",
                f.getRpm(), Flywheel.TARGET_RPM, f.isReady() ? "YES" : "no");
        double low = f.getLowestRpm();
        telemetry.addData("Lowest rpm since gate opened (shot dip)", Double.isNaN(low) || Double.isInfinite(low)
                ? "-" : String.format("%.0f (%.0f%% below target)", low, 100 * (1 - low / Flywheel.TARGET_RPM)));
        telemetry.addData("Turret", "%s, ready %s", turret.getStatus(), turret.isReady() ? "YES" : "no");
        telemetry.addData("Turret cmd / est / aim (deg)", "%.1f / %.1f / %.1f",
                turret.getCmdDeg(), turret.getEstDeg(), turret.getAimDeg());
        telemetry.addData("Target", "%s cell, %.0f in, trim %.1f deg",
                turret.isTargetFar() ? "FAR" : "AUDIENCE", turret.getDistanceIn(), turret.getTrimDeg());
        telemetry.addData("Intake power / A / base", "%.1f / %.2f / %s", pollen.getIntakePower(), pollen.getAmps(),
                pollen.isBaselineValid() ? String.format("%.2f (ball > %.2f)", pollen.getBaselineAmps(),
                        pollen.getBaselineAmps() + PollenSystem.BALL_MARGIN_A) : "measuring");
        telemetry.addData("Transfer", "%.1f, %s", pollen.getTransferPower(), pollen.getTransferWhy());
        telemetry.addData("PD sensor (mm)", "%.0f (ball 4 if < %.0f)", pollen.getDistMm(), PollenSystem.FULL_DISTANCE_MM);
        telemetry.addData("Pose X / Y (in) / heading", "%.1f / %.1f / %.1f  [%s]",
                drive.getXIn(), drive.getYIn(), Math.toDegrees(drive.getHeadingRad()), drive.getStatus());
        telemetry.addData("Flywheel gain " + f.getSelectedName(), "kF %.6f kP %.6f kI %.6f kD %.6f",
                f.getGain(Flywheel.F), f.getGain(Flywheel.P), f.getGain(Flywheel.I), f.getGain(Flywheel.D));
        telemetry.addLine("1: B intake | X flywheel | R TRIGGER shoot | R1 transfer | D-down all off");
        telemetry.addLine("2: Y auto-aim | D-up/down cell | R stick trim | A/B hold reverse intake/transfer");
        telemetry.update();
    }
}
