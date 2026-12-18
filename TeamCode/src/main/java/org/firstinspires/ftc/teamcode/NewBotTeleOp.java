package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Match TeleOp for the NEW robot. Control layout agreed with Eva on 2026-12-09.
 * Everything runs by itself: intake (on from START, reverses at 4 balls, keeps running while shooting), auto-transfer,
 * gate arm, kicker, flywheel and auto-aim. All tuning numbers are in TuningValues.java.
 * The robot's side of the field decides which cell it aims at; its distance to that cell sets the flywheel rpm.
 *
 * Driver 1 (drives and shoots)                Driver 2 (assists)
 *   left stick   drive                          L1 / R1      HOLD = force the LEFT / RIGHT cell, let go = automatic
 *   right stick  turn                           Y            auto-aim on/off (starts ON)
 *   R2 (hold)    SHOOT the volley               D-pad L/R    turn the turret by hand (only while auto-aim is off)
 *   R1           pause / resume the intake      right stick  aim trim (press the stick = trim back to 0)
 *   L1 (hold)    spit out (intake backwards)    A            auto-transfer on/off (starts ON)
 *   A            reset field heading            B (hold)     transfer backwards (clear a jam)
 *   Back/Share   field / robot relative         Back/Share   re-localize: press with the robot on the start spot
 *                                               R2 (hold)    OVERRIDE: shoot NOW, no waiting for rpm or turret
 */
@TeleOp(name = "New Bot", group = "At")
public class NewBotTeleOp extends OpMode {
    private final Control control = new Control();   // drive sticks, A and Back of gamepad 1 (shared with BWLL)
    private Drive drive;
    private PollenSystem pollen;
    private TurretServo turret;

    private Field.Alliance alliance = Field.Alliance.RED;
    private final ElapsedTime initTimer = new ElapsedTime();
    private boolean startPoseSet = false;
    private boolean farShot = false;   // flywheel is on the far (> 2 m) speed
    private boolean last1R1 = false, last2A = false, last2Y = false, last2Back = false;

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

        telemetry.addData("Alliance", "%s   (D-pad LEFT = red, RIGHT = blue)", alliance);
        telemetry.addLine("Robot on the START SPOT, shooter pointing FORWARD.");
        telemetry.addData("Pinpoint", drive.getStatus());
        telemetry.update();
    }

    @Override
    public void start() {
        if (!startPoseSet) { drive.setStartPose(alliance); startPoseSet = true; }
        drive.start();
        pollen.start();
        pollen.setFlywheelOn(true);    // flywheel spins the whole match; its target follows the distance (loop)
        pollen.setIntakeOn(true);      // intake is automatic from the start
        pollen.setAutoTransfer(true);
        turret.start();
    }

    @Override
    public void loop() {
        control.update(gamepad1, gamepad2);
        drive.update(control);

        // ---- Driver 1 ----
        if (gamepad1.right_bumper && !last1R1) pollen.setIntakeOn(!pollen.isIntakeOn());
        last1R1 = gamepad1.right_bumper;
        // Driver 2 R2 = override: shoots right away, skipping the rpm (2%) and turret-ready checks (Eva 2026-12-15)
        boolean override = gamepad2.right_trigger > 0.5;
        boolean shoot = gamepad1.right_trigger > 0.5 || override;
        boolean spitOut = gamepad1.left_bumper;

        // ---- Driver 2 ----
        if (gamepad2.a && !last2A) { pollen.setAutoTransfer(!pollen.isAutoTransfer()); buzz(); }
        if (gamepad2.y && !last2Y) buzz();                    // TurretServo flips auto-aim itself on the Y press
        if (gamepad2.back && !last2Back) { drive.setStartPose(alliance); buzz(); }
        last2A = gamepad2.a; last2Y = gamepad2.y; last2Back = gamepad2.back;

        // Which cell to aim at is picked automatically in TurretServo, from the robot's side of the field.
        // Driver 2 can hold L1 / R1 to force the cell on their left / right (from the drive station). Red looks along +x
        // from x = 0, so their left = far from the audience; blue looks the other way, so their left = the audience side.
        boolean leftIsFar = alliance == Field.Alliance.RED;
        boolean far      = leftIsFar ? gamepad2.left_bumper  : gamepad2.right_bumper;
        boolean audience = leftIsFar ? gamepad2.right_bumper : gamepad2.left_bumper;
        double manual = (gamepad2.dpad_left ? 1 : 0) - (gamepad2.dpad_right ? 1 : 0);
        // Aim where the robot will be AIM_LEAD_S from now, so the turret doesn't trail behind while driving
        double lead = TuningValues.AIM_LEAD_S;
        turret.update(gamepad2.y, far, audience, /* lockCell: no switching mid-volley */ pollen.isVolley(), manual, control.trim, control.trimReset, alliance,
                drive.getXIn() + drive.getVelXIn() * lead, drive.getYIn() + drive.getVelYIn() * lead,
                drive.getHeadingRad() + drive.getTurnRateRad() * lead, drive.isPoseOk());

        // Flywheel speed from the distance to the cell: the rpm table (TuningValues.RPM_TABLE, USE_RPM_TABLE on), or the
        // old SHOOTER_RPM / SHOOTER_RPM_FAR beyond 2 m (USE_RPM_TABLE off).
        // Set every loop, also while driving (not only when stopped), so it is already at speed when you stop. Uses the distance TurretServo just worked out for
        // the chosen cell. Without odometry we don't know the distance, so use the normal speed.
        double rpm = drive.isPoseOk()
                ? TuningValues.shooterRpm(turret.getLipDistanceM(), farShot) : TuningValues.SHOOTER_RPM;
        farShot = rpm == TuningValues.SHOOTER_RPM_FAR;
        pollen.flywheel.setTargetRpm(rpm);
        pollen.setForceShoot(override);
        pollen.update(shoot, turret.isReady(), spitOut, gamepad2.b);

        showTelemetry(shoot);
    }

    /** Short rumble on both gamepads, so both drivers notice a mode change. */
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

        telemetry.addLine(String.format("%s · %s cell · auto-aim %s · auto-transfer %s",
                alliance, cell, turret.isAutoAim() ? "ON" : "OFF", pollen.isAutoTransfer() ? "ON" : "OFF"));
        telemetry.addLine(String.format("Balls %d / 4%s%s", pollen.getBallCount(),
                pollen.isFull() ? "  FULL" : "", pollen.isIntakeOn() ? "" : "  · INTAKE PAUSED (R1)"));
        telemetry.addLine(String.format("4th-ball sensor PD %.0f mm (ball 4 = under %.0f mm)",
                pollen.getDistMm(), PollenSystem.FULL_DISTANCE_MM));
        telemetry.addLine(String.format("Flywheel %.0f / %.0f rpm for %.2f m  %s", f.getRpm(), f.getTargetRpm(), turret.getLipDistanceM(),
                f.isReady() ? "READY" : (f.isBoosting() ? "BOOST" : "spinning up")));
        telemetry.addLine("Turret " + (turret.isReady() ? "on target" : "moving")
                + String.format("  at %.0f°, aim %.0f° (trim %+.1f°)", turret.getCmdDeg(), turret.getAimDeg(), turret.getTrimDeg()));
        if (pollen.getState() == PollenSystem.Shot.WAIT_READY) telemetry.addLine(String.format(
                "!! GATE WAITING FOR: %s%s   (G2 R2 = shoot anyway)",
                f.isReady() ? "" : String.format("flywheel (%.0f vs %.0f rpm) ", f.getRpm(), f.getTargetRpm()),
                turret.isReady() ? "" : "turret (" + turret.getStatus() + ")"));
        telemetry.addLine(shoot ? (gamepad2.right_trigger > 0.5 ? "OVERRIDE SHOOTING: " : "SHOOTING: ") + pollen.getState() : "Shooter idle");
        telemetry.addLine(String.format("Pose x %.1f  y %.1f  h %.0f°", drive.getXIn(), drive.getYIn(),
                Math.toDegrees(drive.getHeadingRad())));

        // Warnings: only shown when something is wrong
        if (!drive.isPoseOk())  telemetry.addLine("! Odometry problem: " + drive.getStatus());
        if (turret.isClamped()) telemetry.addLine("! Aim is past the turret's cable limit: turn the robot");
        telemetry.update();
    }
}
