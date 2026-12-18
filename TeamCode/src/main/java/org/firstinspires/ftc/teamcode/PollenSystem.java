package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Everything that moves POLLEN on the new robot (spec agreed with Eva, 2026-12-07):
 *   intake "IN", transfer "RT", gate arm "PH", kicker "PK", 4th-ball distance sensor "PD", shooter "PS".
 *
 * Intake: a ball is detected from the intake motor current. The normal (no ball) current is measured every time
 *   the intake starts, and then followed slowly, so battery sag doesn't fool it. A ball starts the transfer for
 *   TRANSFER_RUN_S. When "PD" sees ball 4 for FULL_DELAY_S, the robot is full: the intake reverses (no 5th ball)
 *   and the transfer stops.
 * Shooting (hold the shoot button): wait until the flywheel is at speed and the turret has arrived, open the gate,
 *   run the transfer. Every shot makes the flywheel rpm dip; that dip is how shots are counted. Quick volleys: the
 *   gate stays open, the transfer only pauses if the rpm sagged too far. When no shot comes for NO_SHOT_KICK_S,
 *   the last ball is stuck below the feed wheels, so the kicker lifts it. Once 4 shots are counted the robot is
 *   empty, so there's nothing to kick and the kick is skipped (saves about a second per volley). On release: the kicker goes down first,
 *   the transfer runs backwards briefly (pulls any ball below the arm), and only then the gate closes.
 *
 * No gamepad in here, so the Autonomous can use the same class: call the setters and update().
 */
class PollenSystem {
    // ---------------- Intake current ball detection (tune with telemetry "Intake A") ----------------
    static final double INRUSH_S = 0.3;               // ignore the start-up current spike
    static final double BASELINE_S = 0.5;             // then average this long = the no-ball current
    static final double BALL_MARGIN_A = TuningValues.BALL_MARGIN_A;   // this much above the baseline = a ball
    static final double BALL_HOLD_S = 0.06;           // ...for at least this long (one noisy reading isn't a ball)
    static final double BASELINE_TRACK_TAU_S = 3.0;  // the baseline follows slow changes (battery sag)
    static final double CURRENT_SMOOTHING = 0.5;      // 0..1, smoothing of the current reading per loop
    static final double TRANSFER_RUN_S = TuningValues.TRANSFER_RUN_S; // transfer runs this long after each detected ball
    static final double INTAKE_REVERSE_POWER = -1.0;  // when full

    // ---------------- 4th-ball sensor "PD" ----------------
    static final double FULL_DISTANCE_MM = TuningValues.FULL_DISTANCE_MM; // closer than this = ball 4 is there
    static final double FULL_DELAY_S = TuningValues.FULL_DELAY_S;     // wait this long before reversing the intake
    static final double DROPOUT_S = 0.15;             // a "no ball" reading shorter than this is ignored
    static final int MAX_BALLS = 4;

    // ---------------- Gate arm "PH" and kicker "PK" (REV Smart Robot Servos, 270 deg over 500-2500 us) ----------------
    // The numbers live in TuningValues.java; find them with the "New Bot Servo Tuner" OpMode.
    static final double GATE_CLOSED_POS = TuningValues.GATE_CLOSED_POS;
    static final double GATE_OPEN_POS   = TuningValues.GATE_OPEN_POS;
    static final double GATE_MOVE_S     = TuningValues.GATE_MOVE_S;
    static final double KICK_REST_POS   = TuningValues.KICK_REST_POS;
    static final double KICK_UP_POS     = TuningValues.KICK_UP_POS;
    static final double KICK_UP_S       = TuningValues.KICK_UP_S;
    static final double KICK_DOWN_S     = TuningValues.KICK_DOWN_S;

    // ---------------- Shooting ----------------
    static final double NO_SHOT_KICK_S = 0.5;         // transfer running this long without a shot -> kick
    static final double KICK_GAP_S = 0.25;            // after the first shot: no shot this long -> kick (balls leave ~0.12 s apart)
    static final double EMPTY_AFTER_KICK_S = 0.6;     // no shot this long after a kick -> robot is empty
    private int shotsAtOpen = 0;                      // shots count when the gate opened (shots this volley = shots - this)
    static final double CLEAR_REVERSE_S = 0.15;       // on release: transfer backwards this long before closing
    static final double CLEAR_REVERSE_POWER = -0.5;

    enum Shot { IDLE, WAIT_READY, OPENING, FEEDING, KICK_UP, KICK_DOWN, EMPTY, CLEARING, CLOSING }

    private final DcMotorEx intake;
    private final DcMotor transfer;
    private final ServoImplEx gate, kicker;
    private final DistanceSensor pd;
    final Flywheel flywheel;

    // Commands (set by TeleOp or Auto)
    // flywheelOn: on the whole match (2026-12-15). The heavy coin flywheel needs 2-3 s from 0, so it never stops.
    private boolean intakeOn = false, flywheelOn = true, manualTransfer = false, autoTransferEnabled = true;
    private boolean forceShoot = false;

    // Intake state
    private double intakePower = 0, amps = 0, baselineAmps = 0, baselineSum = 0;
    private int baselineN = 0;
    private boolean baselineValid = false, measuring = false, ballLatched = false, above = false;
    private final ElapsedTime sinceIntakeChange = new ElapsedTime();
    private final ElapsedTime aboveTimer = new ElapsedTime();
    private final ElapsedTime transferTimer = new ElapsedTime();
    private boolean autoTransfer = false;

    // Sensor state
    private double distMm = 999;
    private boolean seen = false, full = false;
    private final ElapsedTime seenTimer = new ElapsedTime();
    private final ElapsedTime lastSeenTimer = new ElapsedTime();

    // Shooting state
    private Shot state = Shot.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private double noShotS = 0;
    private boolean afterKick = false, paused = false, started = false;
    private int ballCount = 0, shots = 0;
    private double transferPower = 0;
    private String transferWhy = "off";
    private final ElapsedTime loopTimer = new ElapsedTime();

    PollenSystem(HardwareMap hw) {
        intake   = hw.get(DcMotorEx.class, "IN");
        transfer = hw.get(DcMotor.class, "RT");
        gate     = hw.get(ServoImplEx.class, "PH");
        kicker   = hw.get(ServoImplEx.class, "PK");
        pd       = hw.get(DistanceSensor.class, "PD");
        flywheel = new Flywheel(hw);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);    // as on the old robot (flipped 2026-12-03)
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        gate.setPwmRange(new PwmControl.PwmRange(500, 2500));    // full 270 deg of the REV Smart Robot Servo
        kicker.setPwmRange(new PwmControl.PwmRange(500, 2500));
        // No servo positions here: nothing may move during INIT. start() sets them.
    }

    /** Call when the match (TeleOp or Auto) starts: servos to their safe positions. */
    void start() {
        gate.setPosition(GATE_CLOSED_POS);
        kicker.setPosition(KICK_REST_POS);
        started = true;
        loopTimer.reset();
    }

    void setIntakeOn(boolean on)         { intakeOn = on; }
    void setFlywheelOn(boolean on)       { flywheelOn = on; }
    void setManualTransfer(boolean on)   { manualTransfer = on; }
    /** Override (driver 2 R2): open the gate right away, without waiting for the rpm or the turret. */
    void setForceShoot(boolean on)       { forceShoot = on; }
    /** Auto-transfer off = "simple mode": the transfer just runs whenever the intake pulls in (until full). */
    void setAutoTransfer(boolean on)     { autoTransferEnabled = on; }
    boolean isAutoTransfer()             { return autoTransferEnabled; }
    boolean isIntakeOn()                 { return intakeOn; }
    boolean isFlywheelOn()               { return flywheelOn; }
    boolean isManualTransfer()           { return manualTransfer; }

    /**
     * @param shootHeld          shoot button held (Auto: true while it wants to shoot)
     * @param turretReady        turret has arrived on target
     * @param reverseIntakeHeld  manual override: intake backwards
     * @param reverseTransferHeld manual override: transfer backwards (only when not shooting)
     */
    void update(boolean shootHeld, boolean turretReady, boolean reverseIntakeHeld, boolean reverseTransferHeld) {
        double dt = Range.clip(loopTimer.seconds(), 1e-3, 0.1);
        loopTimer.reset();
        if (!started) return;

        flywheel.setVolley(isVolley());
        flywheel.update(flywheelOn || state != Shot.IDLE, dt);
        boolean shot = flywheel.pollShot();
        if (TuningValues.SHOTS_BY_TIME) shot = false;   // switch 4: the rpm dip doesn't count shots, the feed time does
        boolean shooting = state == Shot.FEEDING || state == Shot.KICK_UP || state == Shot.KICK_DOWN || state == Shot.EMPTY;
        if (shot && shooting) {
            shots++;
            ballCount = Math.max(0, ballCount - 1);
        }

        // RPM Test only (setFastFeedLogging): while the balls are being fed, skip the slow 4th-ball sensor read (I2C), so
        // the loop runs faster and the rpm trace gets more points per ball. The match TeleOp never turns this on.
        boolean feeding = state == Shot.FEEDING || state == Shot.KICK_UP || state == Shot.KICK_DOWN;
        if (!(fastFeedLogging && feeding && !TuningValues.SHOTS_BY_TIME)) updateSensor();
        boolean newBall = updateIntake(dt, reverseIntakeHeld);
        updateShooting(dt, shootHeld, turretReady, shot && shooting, newBall);

        // ---- Transfer: shooting first, then manual overrides, then full, then the automatic run ----
        if (state.ordinal() >= Shot.OPENING.ordinal()) { /* transferPower set by updateShooting */ }
        else if (reverseTransferHeld) { transferPower = -1; transferWhy = "manual reverse"; }
        else if (manualTransfer)      { transferPower = 1;  transferWhy = "manual (R1)"; }
        else if (full)                { transferPower = 0;  transferWhy = "off: robot full"; }
        else if (!autoTransferEnabled) {
            transferPower = intakePower > 0 ? 1 : 0;
            transferWhy = intakePower > 0 ? "simple mode: runs with the intake" : "off (simple mode, intake off)";
        }
        else if (autoTransfer)        { transferPower = 1;  transferWhy = "auto (ball seen by intake current)"; }
        else                          { transferPower = 0;  transferWhy = "off"; }
        transfer.setPower(transferPower);
    }

    // ---------------- Intake ----------------
    /** @return true on the loop a new ball is detected */
    private boolean updateIntake(double dt, boolean reverseHeld) {
        double want;
        if (reverseHeld)                         want = -1.0;
        else if (!intakeOn)                      want = 0.0;
        else if (isVolley() && !TuningValues.INTAKE_WHILE_SHOOTING) want = 0.0;  // switch 5 off: paused while shooting
        else if (full)                           want = INTAKE_REVERSE_POWER;   // never take a 5th ball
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

        // Only detect while intaking forward, after the start-up spike
        if (intakePower != 1.0 || sinceIntakeChange.seconds() < INRUSH_S) return false;

        double threshold = baselineAmps + BALL_MARGIN_A;
        if (measuring) {
            // Average the no-ball current. Skip readings that already look like a ball (if we have an old baseline).
            if (!baselineValid || amps < threshold) { baselineSum += amps; baselineN++; }
            if (sinceIntakeChange.seconds() >= INRUSH_S + BASELINE_S && baselineN > 0) {
                baselineAmps = baselineSum / baselineN;
                baselineValid = true;
                measuring = false;
            }
        }
        if (!baselineValid) return false;   // very first start: wait for the first baseline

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
                ballLatched = false;   // re-arm only once the current is clearly back down
                if (!measuring) baselineAmps += (amps - baselineAmps) * dt / BASELINE_TRACK_TAU_S;
            }
        }
        return newBall;
    }

    // ---------------- 4th-ball sensor ----------------
    private void updateSensor() {
        distMm = pd.getDistance(DistanceUnit.MM);
        boolean now = distMm < FULL_DISTANCE_MM;
        // Short dropouts (sensor looking through a hole in the ball) don't count as "gone"
        if (now) lastSeenTimer.reset();
        boolean present = now || (seen && lastSeenTimer.seconds() < DROPOUT_S);
        if (present && !seen) seenTimer.reset();
        seen = present;
        full = seen && seenTimer.seconds() >= FULL_DELAY_S;
        if (full) ballCount = MAX_BALLS;
    }

    // ---------------- Shooting ----------------
    private void enter(Shot s) { state = s; stateTimer.reset(); }

    private boolean fastFeedLogging = false;
    /** RPM Test only: skip the 4th-ball sensor while feeding (faster loop = better rpm trace). */
    void setFastFeedLogging(boolean on) { fastFeedLogging = on; }

    /** From the gate opening until it has closed again. */
    boolean isVolley() { return state.ordinal() >= Shot.OPENING.ordinal(); }

    private void updateShooting(double dt, boolean held, boolean turretReady, boolean shot, boolean newBall) {
        double t = stateTimer.seconds();
        switch (state) {
            case IDLE:
                if (held) enter(Shot.WAIT_READY);
                break;
            case WAIT_READY:   // gate still closed, normal transfer logic still runs
                if (!held) { enter(Shot.IDLE); break; }
                if ((flywheel.isReady() && turretReady) || forceShoot) {
                    gate.setPosition(GATE_OPEN_POS);
                    flywheel.resetLowest();
                    flywheel.resetShotDetect();
                    shotsAtOpen = shots;
                    enter(Shot.OPENING);
                }
                break;
            case OPENING:
                setShootTransfer(0, "waiting for the gate to open");
                if (!held) { enter(Shot.CLEARING); break; }
                if (t >= GATE_MOVE_S) { enter(Shot.FEEDING); noShotS = 0; afterKick = false; paused = false; }
                break;
            case FEEDING:
                if (!held) { enter(Shot.CLEARING); break; }
                if (TuningValues.SHOTS_BY_TIME) { setShootTransfer(1, "shooting (timed)"); feedTimed(t); break; }
                if (shot) { noShotS = 0; afterKick = false; }
                // Once the volley has started, the rpm NEVER stops or pauses it (Eva 2026-12-15). The 2% check is only
                // for opening the gate (WAIT_READY). Every shot dips the rpm; the feed keeps going regardless.
                paused = false;
                setShootTransfer(paused ? 0 : 1, paused ? "paused: flywheel recovering" : "shooting");
                if (!paused) noShotS += dt;
                if (shots - shotsAtOpen >= MAX_BALLS) { ballCount = 0; enter(Shot.EMPTY); break; }   // all 4 out: no kick needed
                double emptyWait = TuningValues.EARLY_KICK ? TuningValues.EARLY_EMPTY_AFTER_KICK_S : EMPTY_AFTER_KICK_S;
                if (afterKick && noShotS >= emptyWait) { ballCount = 0; enter(Shot.EMPTY); break; }
                // Once balls are leaving (volley running), a gap of KICK_GAP_S means the last ball is stuck: kick sooner.
                // Before the first shot the feed needs longer to bring the first ball up, so keep the long wait there.
                double kickWait = (shots > shotsAtOpen) ? KICK_GAP_S : NO_SHOT_KICK_S;
                // Switch 6 (early kick): once the first ball is out, kick after EARLY_KICK_AFTER_FIRST_S, not after a gap.
                if (TuningValues.EARLY_KICK && shots > shotsAtOpen) kickWait = TuningValues.EARLY_KICK_AFTER_FIRST_S;
                if (!afterKick && noShotS >= kickWait) {
                    kicker.setPosition(KICK_UP_POS);
                    enter(Shot.KICK_UP);
                }
                break;
            case KICK_UP:      // always finish the kick, even if released
                setShootTransfer(1, "kicking last ball");
                if (t >= KICK_UP_S) { kicker.setPosition(KICK_REST_POS); enter(Shot.KICK_DOWN); }
                break;
            case KICK_DOWN:
                setShootTransfer(1, "kicker going down");
                if (t >= KICK_DOWN_S) {
                    if (!held) enter(Shot.CLEARING);
                    else { enter(Shot.FEEDING); noShotS = 0; afterKick = true; }
                }
                break;
            case EMPTY:
                setShootTransfer(0, "empty (gate open until release)");
                if (!held) { enter(Shot.CLEARING); break; }
                if (newBall || seen) {   // new ball came in
                    // With the intake on while shooting, count this as a new round, or the "4 shots" rule ends it at once
                    if (TuningValues.INTAKE_WHILE_SHOOTING) shotsAtOpen = shots;
                    enter(Shot.FEEDING); noShotS = 0; afterKick = false;
                }
                break;
            case CLEARING:     // pull any ball back below the arm before it closes
                setShootTransfer(CLEAR_REVERSE_POWER, "clearing the gate");
                if (t >= CLEAR_REVERSE_S) { gate.setPosition(GATE_CLOSED_POS); enter(Shot.CLOSING); }
                break;
            case CLOSING:
                setShootTransfer(0, "gate closing");
                if (t >= GATE_MOVE_S) enter(Shot.IDLE);
                break;
        }
    }

    /**
     * Switch 4 (SHOTS_BY_TIME): the volley is done VOLLEY_FEED_S after the feed started, unless the 4th-ball sensor still
     * sees a ball (then up to VOLLEY_FEED_MAX_S). Every ball the robot thought it held counts as shot. Then one kick
     * (if KICK_AFTER_TIMED_VOLLEY), and after the kick EMPTY_AFTER_KICK_S more feeding before "empty".
     * @param t seconds since FEEDING started
     */
    private void feedTimed(double t) {
        if (afterKick) {
            if (t >= EMPTY_AFTER_KICK_S) enter(Shot.EMPTY);
            return;
        }
        boolean done = t >= TuningValues.VOLLEY_FEED_MAX_S || (t >= TuningValues.VOLLEY_FEED_S && !seen);
        if (!done) return;
        shots += ballCount;
        ballCount = 0;
        if (TuningValues.KICK_AFTER_TIMED_VOLLEY) {
            kicker.setPosition(KICK_UP_POS);
            enter(Shot.KICK_UP);
        } else {
            enter(Shot.EMPTY);
        }
    }

    private void setShootTransfer(double p, String why) { transferPower = p; transferWhy = why; }

    void stop() {
        intake.setPower(0);
        transfer.setPower(0);
        flywheel.stop();
    }

    // ---------------- Telemetry ----------------
    Shot getState()          { return state; }
    int getBallCount()       { return ballCount; }
    int getShots()           { return shots; }
    boolean isFull()         { return full; }
    double getDistMm()       { return distMm; }
    double getAmps()         { return amps; }
    double getBaselineAmps() { return baselineAmps; }
    boolean isBaselineValid(){ return baselineValid; }
    double getIntakePower()  { return intakePower; }
    double getTransferPower(){ return transferPower; }
    String getTransferWhy()  { return transferWhy; }
}

/**
 * Shooter flywheel "PS": own PIDF velocity loop (gains from the old robot), plus shot detection from the rpm dip.
 */
class Flywheel {
    // Speed the flywheel aims for. Starts at the base rpm; the New Bot TeleOp changes it every loop with setTargetRpm()
    // from the distance to the HIVE. "ready", "sagging" and shot counting all compare against this number.
    private double targetRpm = TuningValues.SHOOTER_RPM;
    static final double CPR = 28;
    static final double READY_FRAC = TuningValues.SHOOTER_READY_FRAC;   // within 2% of target (either way) = ready
    static final double SAG_FRAC = 0.08;       // more than 8% below target = pause the feed (volleys)
    // Shot detection. In a quick volley the 4 balls leave about 0.12 s apart and the flywheel never gets back to its
    // target in between (first RPM test, 2026-12-15: the old "back within 4%, then 6% below" rule counted 1 shot instead
    // of 4). So now each ball is its own dip: a fall of DIP_DROP_RPM from the highest rpm since the last ball counts as a
    // shot, and the next ball can count once the rpm has climbed DIP_RISE_RPM back up from the bottom of that dip.
    // Checked on the 5 recorded volleys: 4 shots in every one. The rpm reading comes in steps of about 43 rpm.
    static final double DIP_DROP_RPM = 200;
    static final double DIP_RISE_RPM = 150;
    static final double DIP_REARM_S = 0.5;     // safety: stuck "in a dip" this long -> start looking for the next ball

    static final int F = 0, P = 1, I = 2, D = 3;
    static final String[] NAMES = {"kF", "kP", "kI", "kD"};
    static final double[] STEPS = {0.00001, 0.0001, 0.000001, 0.00001};
    // kF: with the battery correction (switch 1) it is the kF for a 12.0 V battery.
    private final double[] gains = {TuningValues.FLYWHEEL_VOLTAGE_COMP ? TuningValues.SHOOTER_KF_12V : TuningValues.SHOOTER_KF,
            TuningValues.SHOOTER_KP,
            TuningValues.SHOOTER_KI, TuningValues.SHOOTER_KD};
    private int selected = F;
    private boolean lastNext = false, lastUp = false, lastDown = false;

    private final DcMotorEx motor;
    private double integral = 0, lastMeasured = 0, power = 0, rpm = 0;
    private boolean on = false, dipArmed = false, shotEvent = false;
    private double dipPeak = 0, dipValley = 0, dipTime = 0;
    // Battery (switch 1) and full-power boost (switch 3)
    private final VoltageSensor battery;
    private double volts = 12.0, rawVolts = Double.NaN;
    private boolean voltsValid = false, boostWindow = false, boosting = false;

    Flywheel(HardwareMap hw) {
        battery = hw.voltageSensor.iterator().next();
        motor = hw.get(DcMotorEx.class, "PS");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // our own loop sets the power
    }

    private boolean volley = false;
    /** PollenSystem tells the flywheel when the gate is open (for the full-power boost, switch 3). */
    void setVolley(boolean v) { volley = v; }

    void update(boolean wantOn, double dt) {
        on = wantOn;
        double measured = motor.getVelocity();
        rpm = measured * 60.0 / CPR;
        double target = targetRpm * CPR / 60.0;
        double ffScale = 1.0;
        if (TuningValues.FLYWHEEL_VOLTAGE_COMP) {
            double v = battery.getVoltage();
            rawVolts = v;
            if (v > 7) {   // 0 or nonsense when the hub can't read it: then keep the last good value
                if (!voltsValid) { volts = v; voltsValid = true; }
                else volts += (v - volts) * Math.min(1, dt / TuningValues.VOLTAGE_SMOOTH_S);
            }
            ffScale = 12.0 / Range.clip(volts, 9, 15);
        }
        // Boost window: opens with the gate, ends once the gate is closed AND the rpm is back near target.
        double boostBelow = targetRpm * (1 - TuningValues.FEED_BOOST_FRAC);
        if (!volley && boostWindow && rpm >= boostBelow) boostWindow = false;
        if (volley) boostWindow = true;
        boosting = TuningValues.FLYWHEEL_FEED_BOOST && on && boostWindow && rpm < boostBelow;
        if (on) {
            double error = target - measured;
            integral += error * dt;
            if (gains[I] > 0) {
                double limit = 0.3 / gains[I];
                integral = Range.clip(integral, -limit, limit);
            }
            double derivative = -(measured - lastMeasured) / dt;
            // With the strong kP (switch 2) it may go negative (down to -SHOOTER_MAX_BRAKE) so it can brake, not only
            // coast down. The old controller (16 Dec) never went below 0.
            double minPower = TuningValues.FLYWHEEL_STRONG_KP ? -TuningValues.SHOOTER_MAX_BRAKE : 0;
            power = boosting ? 1.0
                    : Range.clip(gains[F] * ffScale * target + gains[P] * error + gains[I] * integral + gains[D] * derivative,
                    minPower, 1);
        } else {
            power = 0;
            integral = 0;
        }
        motor.setPower(power);
        lastMeasured = measured;

        // Shot = rpm falls from near target to clearly below it
        if (!on) { dipArmed = true; dipPeak = rpm; }
        else if (dipArmed) {                        // waiting for the next ball: track the top, a big fall = a shot
            dipPeak = Math.max(dipPeak, rpm);
            if (dipPeak - rpm >= DIP_DROP_RPM) { dipArmed = false; dipValley = rpm; dipTime = 0; shotEvent = true; }
        } else {                                    // inside a dip: track the bottom, re-arm once it climbs back up
            dipValley = Math.min(dipValley, rpm);
            dipTime += dt;
            if (rpm - dipValley >= DIP_RISE_RPM || dipTime >= DIP_REARM_S) { dipArmed = true; dipPeak = rpm; }
        }
        if (on) lowestRpm = Math.min(lowestRpm, rpm);
    }

    /** True once per detected shot. */
    boolean pollShot() { boolean s = shotEvent; shotEvent = false; return s; }

    /** Lowest rpm since the gate last opened: shows how deep a volley pulls the flywheel down. */
    private double lowestRpm = Double.NaN;
    void resetLowest()     { lowestRpm = Double.POSITIVE_INFINITY; }
    /** Call when the gate opens: start looking for the first ball from the speed right now. */
    void resetShotDetect() { dipArmed = true; dipPeak = rpm; }
    double getLowestRpm()  { return lowestRpm; }

    // Ready = within 2% of target, above OR below (2026-12-15). Too fast now also waits: the controller can brake, so
    // after a switch from the far to the normal speed it gets there quickly.
    // Old controller (switch 2 off, as on 16 Dec): ready = at most 3% below target, no upper limit, because the weak kP
    // couldn't pull an overspeed down and the gate would never open on a full battery.
    boolean isReady()   {
        if (!on) return false;
        if (!TuningValues.FLYWHEEL_STRONG_KP) return rpm >= targetRpm * (1 - OLD_READY_FRAC);
        return Math.abs(rpm - targetRpm) <= targetRpm * READY_FRAC;
    }
    static final double OLD_READY_FRAC = 0.03;
    boolean isSagging() { return rpm < targetRpm * (1 - SAG_FRAC); }

    void tune(boolean next, boolean up, boolean down) {
        if (next && !lastNext) selected = (selected + 1) % gains.length;
        if (up && !lastUp)     gains[selected] += STEPS[selected];
        if (down && !lastDown) gains[selected] = Math.max(0, gains[selected] - STEPS[selected]);
        lastNext = next; lastUp = up; lastDown = down;
    }

    void stop() { motor.setPower(0); }

    void setTargetRpm(double r) { targetRpm = r; }
    double getTargetRpm()     { return targetRpm; }
    double getRpm()           { return rpm; }
    /** Flywheel motor current in amps. Reads the hub each call, so only call it when you need it (RPM test). */
    double getCurrentAmps()   { return motor.getCurrent(CurrentUnit.AMPS); }
    double getPower()         { return power; }
    /** Smoothed battery voltage the feedforward uses (only read with switch 1 on; else 12.0). */
    double getVolts()         { return volts; }
    /** Battery voltage read this loop for switch 1 (NaN with switch 1 off). Lets the RPM Test log it without a 2nd read. */
    double getRawVolts()      { return rawVolts; }
    boolean isBoosting()      { return boosting; }
    boolean isOn()            { return on; }
    String getSelectedName()  { return NAMES[selected]; }
    double getGain(int i)     { return gains[i]; }
}
