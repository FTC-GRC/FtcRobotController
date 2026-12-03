package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Measures how fast the turret turns at each servo power, so auto-aim can be tuned.
 * Turret pointing forward at INIT. Press A on gamepad 1 to run (about 15 s). B stops.
 * Each step: +power for 0.4 s, pause, -power for 0.4 s (back to about where it started), pause.
 * A step ends early if the turret gets more than 120 deg from forward (cables).
 */
@TeleOp(name = "Turret Test (speed per power)", group = "Test")
public class TurretTest extends OpMode {
    static final double[] POWERS = {0.03, 0.06, 0.1, 0.15, 0.2, 0.3, 0.4, 0.6, 0.8, 1.0};
    static final double PUSH_S = 0.4, MEASURE_FROM_S = 0.15, PAUSE_S = 0.5;

    private CRServo servo;
    private DcMotor encoder;
    private final ElapsedTime t = new ElapsedTime();
    private int step = -1, phase = 0;        // phase 0 = +push, 1 = pause, 2 = -push, 3 = pause
    private double a0, t0;
    private final double[] up = new double[POWERS.length], down = new double[POWERS.length];
    private final double[] coastUp = new double[POWERS.length];
    private double pushEndAngle;

    @Override public void init() {
        servo = hardwareMap.get(CRServo.class, "PR");
        encoder = hardwareMap.get(DcMotor.class, "PE");
        servo.setDirection(Turret.SERVO_DIRECTION);
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private double angle() {
        return Turret.ENCODER_SIGN * encoder.getCurrentPosition() / Turret.COUNTS_PER_TURRET_DEG;
    }

    @Override public void loop() {
        double a = angle();
        if (gamepad1.b) step = POWERS.length;
        if (step < 0 && gamepad1.a) { step = 0; phase = 0; t.reset(); }

        double power = 0;
        if (step >= 0 && step < POWERS.length) {
            double p = POWERS[step], s = t.seconds();
            boolean far = Math.abs(a) > 120;
            if (phase == 0 || phase == 2) {
                double sign = phase == 0 ? 1 : -1;
                if (s >= MEASURE_FROM_S && t0 == 0) { t0 = s; a0 = a; }
                if (s >= PUSH_S || far) {
                    double sp = t0 > 0 && s > t0 ? (a - a0) / (s - t0) : 0;
                    if (phase == 0) up[step] = sp; else down[step] = sp;
                    pushEndAngle = a;
                    phase++; t.reset(); t0 = 0;
                } else power = sign * p;
            } else {
                if (phase == 1 && s > 0.25 && coastUp[step] == 0) coastUp[step] = a - pushEndAngle + 1e-9;
                if (s >= PAUSE_S) {
                    phase = (phase + 1) % 4; t.reset(); t0 = 0;
                    if (phase == 0) step++;
                }
            }
        }
        servo.setPower(power);

        telemetry.addLine(step < 0 ? "Turret forward, then press A (gamepad 1). B = stop." :
                step < POWERS.length ? "RUNNING... (B = stop)" : "DONE: photo of this screen please");
        telemetry.addData("Turret angle (deg) / power", "%.1f / %.2f", a, power);
        telemetry.addLine("power: speed + / speed - (deg/s) / coast after + (deg)");
        for (int i = 0; i < POWERS.length; i++) {
            telemetry.addLine(String.format("%.2f: %5.0f / %5.0f / %4.1f", POWERS[i], up[i], down[i], coastUp[i]));
        }
        telemetry.update();
    }

    @Override public void stop() { servo.setPower(0); }
}
