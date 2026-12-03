package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.Locale;

/**
 * Measures the turret servo and saves the numbers on the Control Hub; BWLL loads them at INIT.
 * Run it again after any change to the turret, the servo, or its settings.
 *
 * Turret pointing straight forward at INIT. Robot on the floor, nothing touching the turret.
 *  STEP 1 (before A): hold D-pad LEFT on gamepad 1. The turret must turn LEFT (counter-clockwise seen from above)
 *         and "Turret angle" must go UP. D-pad up/down changes the test power.
 *  STEP 2 (before A): turn it with the D-pad until the shooter points exactly sideways (left): angle must read 90.
 *         Then bring it back to forward (angle 0).
 *  STEP 3: press A. It measures for about 1 minute, turning up to about 60 deg each way. B = abort.
 *         At the end it saves and shows the result. Take a photo of the screen.
 */
@TeleOp(name = "Turret Calibrate", group = "Test")
public class TurretCalibrate extends OpMode {
    // Breakaway: power rises slowly until the turret moves 0.7 deg. 2 times each way.
    static final int RAMPS = 4;
    static final double RAMP_RATE_PER_S = 0.05, RAMP_MAX = 0.45, MOVED_DEG = 0.7;
    // Speed table: extra power on top of the breakaway power, each pushed left then right.
    static final double[] EXTRA = {0.02, 0.04, 0.07, 0.10, 0.15, 0.20, 0.30, 0.45};
    // Each push starts from the other side (PREP moves it to -/+ START_DEG) and stops at +/- PUSH_LIMIT_DEG.
    static final double START_DEG = 45, PUSH_LIMIT_DEG = 60, PUSH_MAX_S = 1.5, MEASURE_AFTER_S = 0.12;
    static final double PREP_EXTRA = 0.08, PREP_MAX_S = 4;
    static final double PAUSE_S = 0.6, SAFETY_DEG = 120;

    enum State { IDLE, DRIFT, RAMP, PREP, PUSH, PAUSE, RETURN, DONE, FAILED }

    private CRServo servo;
    private DcMotorEx encoder;
    private final ElapsedTime t = new ElapsedTime();
    private State state = State.IDLE;
    private State afterPause;
    private String message = "";
    private double jogPower = 0.15;
    private boolean lastUp = false, lastDown = false;

    private double a0, base, driftDegS;
    private int ramp = 0;
    private final double[] breakaway = new double[RAMPS];   // signed power where it started to move
    private double pUp, pDown;
    private int push = 0;                                    // 0..2*EXTRA.length-1, even = left, odd = right
    private final double[] speedLeft = new double[EXTRA.length], speedRight = new double[EXTRA.length];
    private double speedSum; private int speedN;
    private final TurretCalibration cal = new TurretCalibration();

    @Override public void init() {
        servo = hardwareMap.get(CRServo.class, "PR");
        encoder = hardwareMap.get(DcMotorEx.class, "PE");
        servo.setDirection(Turret.SERVO_DIRECTION);
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        TurretCalibration old = TurretCalibration.load();
        message = "Saved now: " + old.describe();
    }

    private double angle() { return Turret.ENCODER_SIGN * encoder.getCurrentPosition() / Turret.COUNTS_PER_TURRET_DEG; }
    private double speed() { return Turret.ENCODER_SIGN * encoder.getVelocity() / Turret.COUNTS_PER_TURRET_DEG; }

    private void go(State s) { state = s; t.reset(); a0 = angle(); base = a0; speedSum = 0; speedN = 0; }
    private void pauseThen(State next) { afterPause = next; go(State.PAUSE); }
    private void fail(String why) { message = why; go(State.FAILED); }

    @Override public void loop() {
        double a = angle(), v = speed(), s = t.seconds();
        double power = 0;

        if (gamepad1.b && state != State.IDLE) { message = "Aborted"; go(State.IDLE); }
        if (Math.abs(a) > SAFETY_DEG && state != State.IDLE && state != State.RETURN && state != State.DONE
                && state != State.FAILED) {
            fail("STOPPED: turret went past " + SAFETY_DEG + " deg. Check step 1 (directions).");
        }

        switch (state) {
            case IDLE:
                if (gamepad1.dpad_up && !lastUp)     jogPower = Math.min(jogPower + 0.01, 1.0);
                if (gamepad1.dpad_down && !lastDown) jogPower = Math.max(jogPower - 0.01, 0.0);
                power = gamepad1.dpad_left ? jogPower : gamepad1.dpad_right ? -jogPower : 0;
                if (gamepad1.a) { message = ""; go(State.DRIFT); }
                break;

            case DRIFT:   // power exactly 0 for 1.5 s: does the servo creep?
                if (s > 0.3 && speedN == 0) a0 = a;   // ignore the first 0.3 s
                if (s > 0.3) speedN++;
                if (s >= 1.8) {
                    driftDegS = (a - a0) / 1.5;
                    ramp = 0;
                    go(State.RAMP);
                }
                break;

            case RAMP: {
                double sign = ramp % 2 == 0 ? 1 : -1;
                double p = Math.min(RAMP_RATE_PER_S * s, RAMP_MAX);
                power = sign * p;
                // Movement in the ramp's direction, measured from the furthest point the other way
                // (the servo may creep the other way at low power).
                base = sign > 0 ? Math.min(base, a) : Math.max(base, a);
                if (p > 0.2 && (a0 - a) * sign > 20) {
                    fail("WRONG WAY: power + made the angle go DOWN. Flip Turret.ENCODER_SIGN (see step 1).");
                    break;
                }
                if ((a - base) * sign >= MOVED_DEG) {
                    breakaway[ramp] = power;
                    ramp++;
                    if (ramp < RAMPS) pauseThen(State.RAMP);
                    else {
                        pUp = (breakaway[0] + breakaway[2]) / 2;      // positive
                        pDown = (breakaway[1] + breakaway[3]) / 2;    // negative
                        cal.neutral = (pUp + pDown) / 2;
                        cal.minPower = (pUp - pDown) / 2;
                        if (cal.minPower > 0.4) { fail(String.format(Locale.US,
                                "Servo needs %.2f power to move: turret binding, or servo not in continuous mode?", cal.minPower)); break; }
                        push = 0;
                        pauseThen(State.PREP);
                    }
                } else if (p >= RAMP_MAX && s > RAMP_MAX / RAMP_RATE_PER_S + 0.5) {
                    fail("Turret didn't move at power " + RAMP_MAX + ": encoder PE not counting, servo PR not powered, or jammed.");
                }
                break;
            }

            case PREP: {   // move to the far side, so the push has room to reach full speed
                double sign = push % 2 == 0 ? 1 : -1;   // direction of the coming push
                boolean ready = sign > 0 ? a <= -START_DEG : a >= START_DEG;
                if (ready || s > PREP_MAX_S) { pauseThen(State.PUSH); break; }
                power = cal.neutral - sign * (cal.minPower + PREP_EXTRA);
                break;
            }

            case PUSH: {
                int i = push / 2;
                double sign = push % 2 == 0 ? 1 : -1;
                power = cal.neutral + sign * (cal.minPower + EXTRA[i]);
                if (s >= MEASURE_AFTER_S) { speedSum += v; speedN++; }
                boolean far = sign > 0 ? a > PUSH_LIMIT_DEG : a < -PUSH_LIMIT_DEG;
                if (far || s >= PUSH_MAX_S) {
                    double sp = speedN > 0 ? speedSum / speedN : v;
                    if (sign > 0) speedLeft[i] = sp; else speedRight[i] = sp;
                    push++;
                    power = cal.neutral;
                    if (push < 2 * EXTRA.length) pauseThen(State.PREP);
                    else { finish(); go(State.RETURN); }
                }
                break;
            }

            case PAUSE:
                power = cal.neutral;
                if (s >= PAUSE_S) go(afterPause);
                break;

            case RETURN:   // back to 0 with the new numbers (only if they were good)
                if (!cal.fromFile || Math.abs(a) < 1.5 || s > 4) { go(cal.fromFile ? State.DONE : State.FAILED); break; }
                power = cal.powerFor(Range.clip(4 * (0 - a), -90, 90));
                break;

            case DONE:
            case FAILED:   // press STOP, then INIT again to redo
                power = cal.fromFile ? cal.neutral : 0;
                break;
        }
        lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
        servo.setPower(power);

        // ---------------- Screen ----------------
        telemetry.addData("State", state);
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.addData("Turret angle (deg) / speed (deg/s)", "%.1f / %.0f", a, v);
        telemetry.addData("Power", "%.3f", power);
        if (state == State.IDLE) {
            telemetry.addLine("1. Hold D-pad LEFT: turret must turn LEFT (CCW from above) and the angle must go UP.");
            telemetry.addLine("   Turns right -> flip Turret.SERVO_DIRECTION. Angle goes down -> flip Turret.ENCODER_SIGN.");
            telemetry.addData("   Test power (D-pad up/down)", "%.2f", jogPower);
            telemetry.addLine("2. Point the shooter exactly LEFT (sideways): angle must read 90 (+/- 3). Then back to 0.");
            telemetry.addLine("3. Press A to measure (about 1 minute, B = abort). Keep hands off.");
        }
        telemetry.addData("Creep at power 0 (deg/s)", "%.1f", driftDegS);
        telemetry.addData("Starts moving at power (left / right)", "%.3f / %.3f", pUp, pDown);
        telemetry.addData("=> neutral / min power", "%.3f / %.3f", cal.neutral, cal.minPower);
        telemetry.addLine("extra power: speed left / right (deg/s)");
        for (int i = 0; i < EXTRA.length; i++) {
            telemetry.addLine(String.format(Locale.US, "  +%.2f: %5.0f / %5.0f", EXTRA[i], speedLeft[i], speedRight[i]));
        }
        if (state == State.DONE || state == State.RETURN) telemetry.addLine("SAVED: " + cal.describe());
        if (state == State.DONE || state == State.FAILED) telemetry.addLine("Take a photo of this screen.");
        telemetry.update();
    }

    /** Fit the speed table: speed = degSPerPower x extra, up to where the servo stops getting faster. */
    private void finish() {
        double max = 0;
        for (int i = 0; i < EXTRA.length; i++) max = Math.max(max, Math.min(speedLeft[i], -speedRight[i]));
        // Any push that went the wrong way = direction problem
        for (int i = 0; i < EXTRA.length; i++) {
            if (speedLeft[i] < -5 || speedRight[i] > 5) {
                message = "WRONG WAY during the speed test: check step 1 (SERVO_DIRECTION / ENCODER_SIGN). Not saved.";
                return;
            }
        }
        double sxy = 0, sxx = 0;
        cal.maxPower = cal.minPower + EXTRA[EXTRA.length - 1];
        boolean maxFound = false;
        for (int i = 0; i < EXTRA.length; i++) {
            double sp = (speedLeft[i] - speedRight[i]) / 2;   // average of both directions, positive
            if (sp < 0.85 * max) { sxy += EXTRA[i] * sp; sxx += EXTRA[i] * EXTRA[i]; }
            if (!maxFound && sp >= 0.9 * max) { cal.maxPower = cal.minPower + EXTRA[i]; maxFound = true; }
        }
        if (sxx == 0 || max < 20) {
            message = String.format(Locale.US, "Couldn't fit the speeds (max %.0f deg/s). Not saved.", max);
            return;
        }
        cal.degSPerPower = sxy / sxx;
        cal.save();
        message = String.format(Locale.US, "OK. Fastest %.0f deg/s.%s", max,
                Math.abs(cal.neutral) > 0.05 ? " Servo centre is off: fine, the code uses the measured neutral." : "");
    }

    @Override public void stop() { servo.setPower(cal.fromFile ? cal.neutral : 0); }
}
