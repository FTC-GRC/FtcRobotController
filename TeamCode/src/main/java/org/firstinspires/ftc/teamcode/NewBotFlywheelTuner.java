package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Tune the shooter flywheel "PS" (these buttons used to be in the match TeleOp). Gamepad 1:
 *   A                 flywheel on/off
 *   R1                pick the next gain (kF, kP, kI, kD)
 *   D-pad up/down     change the picked gain one step
 * Starts from the gains in TuningValues.java. Type the good ones back into TuningValues (SHOOTER_KF ...).
 */
@TeleOp(name = "New Bot Flywheel Tuner", group = "Test")
public class NewBotFlywheelTuner extends OpMode {
    private Flywheel flywheel;
    private boolean on = false, lastA = false;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        flywheel = new Flywheel(hardwareMap);
    }

    @Override
    public void loop() {
        double dt = Range.clip(loopTimer.seconds(), 1e-3, 0.1);
        loopTimer.reset();
        if (gamepad1.a && !lastA) on = !on;
        lastA = gamepad1.a;
        flywheel.tune(gamepad1.right_bumper, gamepad1.dpad_up, gamepad1.dpad_down);
        flywheel.update(on, dt);

        telemetry.addData("Flywheel", on ? "ON (A = off)" : "off (A = on)");
        telemetry.addData("rpm / target", "%.0f / %.0f", flywheel.getRpm(), flywheel.getTargetRpm());
        telemetry.addData("Motor power", "%.2f", flywheel.getPower());
        telemetry.addData("Battery comp", TuningValues.FLYWHEEL_VOLTAGE_COMP
                ? String.format("ON, %.2f V (kF below is the kF at 12 V)", flywheel.getVolts()) : "off");
        telemetry.addData("Picked (R1)", flywheel.getSelectedName());
        telemetry.addData("Gains", "kF %.6f  kP %.6f  kI %.6f  kD %.6f",
                flywheel.getGain(Flywheel.F), flywheel.getGain(Flywheel.P),
                flywheel.getGain(Flywheel.I), flywheel.getGain(Flywheel.D));
        telemetry.update();
    }

    @Override
    public void stop() { flywheel.stop(); }
}
