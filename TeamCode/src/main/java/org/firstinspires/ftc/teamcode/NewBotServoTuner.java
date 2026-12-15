package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Finds the numbers the "New Bot" TeleOp needs. Gamepad 1:
 *   D-pad left/right  pick servo (PH gate, PK kicker, PR turret)
 *   A                 enable the picked servo (it only moves after this)
 *   D-pad up/down     position +/- 0.01      bumpers  +/- 0.05
 *   Y                 PR only: jump 0 deg <-> +180 deg and time the move by eye (TURRET_MAX_SPEED must stay below this)
 *   B                 intake on/off (read the no-ball current, then feed a ball and see the jump)
 * Starts from the numbers in TuningValues.java. Type the positions you like back into TuningValues.
 */
@TeleOp(name = "New Bot Servo Tuner", group = "Test")
public class NewBotServoTuner extends OpMode {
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
