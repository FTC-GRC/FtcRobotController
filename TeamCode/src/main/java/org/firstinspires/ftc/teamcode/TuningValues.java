package org.firstinspires.ftc.teamcode;

/**
 * ALL the numbers you tune on the new robot, in one place. The "New Bot" TeleOp, the "New Bot Servo Tuner" and the
 * "New Bot Flywheel Tuner" all read from here, so you change a number once, push, and everything uses it.
 *
 * How to tune a servo: run "New Bot Servo Tuner", nudge the servo until it looks right, read its number off the
 * Driver Station and type it in below. The tuner starts from the numbers in this file.
 *
 * Servo numbers go from 0 to 1. REV Smart Robot Servo (gate, kicker): 0.1 = 27 deg.
 */
final class TuningValues {
    private TuningValues() {}

    // ================= Gate arm "PH" (stops the pollen before the shooter) =================
    static final double GATE_CLOSED_POS = 1.0;     // arm blocks the ball (Servo Tuner on the robot, 2026-12-10)
    static final double GATE_OPEN_POS   = 0.5;     // arm out of the way (Servo Tuner on the robot, 2026-12-10)
    static final double GATE_MOVE_S     = 0.2;     // time the arm needs to open or close

    // ================= Kicker "PK" (lifts the last ball into the shooter) =================
    static final double KICK_REST_POS = 0.48;      // paddle down (Servo Tuner on the robot, 2026-12-10)
    static final double KICK_UP_POS   = 0.82;      // paddle up (Servo Tuner on the robot, 2026-12-10). Never past the bridge in plank 2
    static final double KICK_UP_S     = 0.6;       // time the paddle stays going up (0.3 was too short to reach KICK_UP_POS)
    static final double KICK_DOWN_S   = 0.3;       // ...and down

    // ================= Turret "PR" (Swyft servo in position mode, 320 deg) =================
    static final double TURRET_FORWARD_POS = 0.5;  // TUNE: servo number where the shooter points straight forward
    /** How far the turret may turn. Must be MORE than 180 both ways: the overlap behind the robot stops it from flipping a
     *  full turn when the HIVE is straight behind. CHECK the cables reach this. The servo itself ends at 189.8. */
    static final double TURRET_MIN_DEG = -188.0;
    static final double TURRET_MAX_DEG = 188.0;
    /** Top speed of the turret command, deg/s. Keep it below what the servo can really do. */
    static final double TURRET_MAX_SPEED = 200.0;
    /** How quickly the turret speeds up, brakes and reverses, deg/s per second. Gears skip -> lower. Too slow -> raise. */
    static final double TURRET_MAX_ACCEL = 800.0;
    static final double TURRET_SETTLE_S = 0.15;    // on target this long before shooting
    static final boolean TURRET_REVERSED = false;  // set true if +deg turns the turret RIGHT instead of left
    /** Auto-aim aims this far ahead (pose + speed x time), so the turret doesn't trail while driving (BWLL, 2026-12-09).
     *  Still lags while moving -> raise. Overshoots when the robot stops -> lower. */
    static final double AIM_LEAD_S = 0.15;

    // ================= Shooter flywheel "PS" =================
    // Two speeds, picked from the distance (turret centre to the CELL's bottom lip). Eva 2026-12-15.
    // 2026-12-18: with USE_RPM_TABLE (below) on, the table is used instead. SHOOTER_RPM is then only the speed when
    // odometry fails (distance unknown); SHOOTER_RPM_FAR / FAR_SHOT_M are not used.
    /** Normal speed: every distance up to FAR_SHOT_M, and also whenever odometry fails (distance unknown). The New Bot
     *  RPM Test also starts here. 2026-12-16 (Eva): set so the flywheel STARTS a volley where the two perfect 4/4 videos
     *  started: 3000 rpm (IMG_0674) and 2957 rpm (IMG_0681, volley 3), both from one spot. Without switches 1/2 the old
     *  control runs ~130 rpm above its target, so the target is lower then. Balls go long with 3 or 4 on -> lower it. */
    // 2026-12-17: best from the latest RPM test (run rpm_20261217_134205: 2575 rpm at 1.40 m, switches 1+2+3 on, ~33/40 in).
    static final double SHOOTER_RPM = 2575;
    /** Speed for long shots, further than FAR_SHOT_M. Needs about 92% motor power: on a low battery it may not get
     *  up to speed, and then the robot waits and doesn't shoot. */
    // 2026-12-17: was 4100, which the flywheel can't reach any more (needs more than 100% power with the new kF, so the
    // gate waited for ever). 3100 = same ratio to the near speed as before (4100 / 3420 = 1.2). NOT TESTED: re-check it.
    static final double SHOOTER_RPM_FAR = 3100;   // CHECK: with the old weak kP it probably also ran a bit faster than
                                                  // 4100. Not measured, so left as it was; re-check the long shot.
    static final double FAR_SHOT_M = 2.0;
    /** Coming back in, it only drops to SHOOTER_RPM below FAR_SHOT_M minus this, so odometry jitter right at 2.0 m
     *  doesn't make the flywheel speed jump back and forth. */
    static final double FAR_SHOT_MARGIN_M = 0.05;

    /** Flywheel rpm for this distance. wasFar = whether the last loop used the far speed (for the margin above).
     *  Example: 1.65 m -> 3570. 2.3 m -> 4100. Driving back in from 2.3 m, it stays 4100 until below 1.95 m. */
    static double shooterRpm(double distanceM, boolean wasFar) {
        if (USE_RPM_TABLE) return tableRpm(distanceM);
        boolean far = distanceM > (wasFar ? FAR_SHOT_M - FAR_SHOT_MARGIN_M : FAR_SHOT_M);
        return far ? SHOOTER_RPM_FAR : SHOOTER_RPM;
    }

    // ================= rpm by distance (2026-12-18) =================
    /** true = the flywheel rpm follows RPM_TABLE (smoothly, from the distance). false = the old two speeds above. */
    static final boolean USE_RPM_TABLE = true;
    /** Distance (turret centre to the cell's bottom lip, metres) and the rpm for it.
     *  ONLY 1.40 m IS MEASURED (17 Dec, run rpm_20261217_134205, 2575 rpm, ~33/40 in, switches 1-3 on). The other
     *  rows come from the flight model (drag, 65 deg launch, the cell height seen in the 17 Dec video), scaled so it
     *  gives 2575 at 1.40 m. Fix each row with the New Bot RPM Test: shoot a few volleys there and put in the best rpm.
     *  - It is lowest near 1.2 m: closer than that the ball must go steeper up, so it needs a bit more speed again.
     *  - Further away every 1% of rpm moves the ball more (1.4 m: 3.3 cm, 2.5 m: 7.7 cm), so far volleys miss more.
     *  - Above ~3100 rpm the motor has almost no power left for the dip (kF x speed ~ 100% at 12 V).
     *  Closer than the first row / further than the last: that row's rpm is used. */
    static final double[] RPM_TABLE_M   = {1.00, 1.20, 1.40, 1.60, 1.80, 2.00, 2.20, 2.50};
    static final double[] RPM_TABLE_RPM = {2565, 2530, 2575, 2655, 2745, 2845, 2950, 3110};

    /** rpm for this distance, straight-line in between the table rows. Example: 1.50 m -> 2615. */
    static double tableRpm(double distanceM) {
        int n = RPM_TABLE_M.length;
        if (distanceM <= RPM_TABLE_M[0]) return RPM_TABLE_RPM[0];
        if (distanceM >= RPM_TABLE_M[n - 1]) return RPM_TABLE_RPM[n - 1];
        int i = 1;
        while (RPM_TABLE_M[i] < distanceM) i++;
        double f = (distanceM - RPM_TABLE_M[i - 1]) / (RPM_TABLE_M[i] - RPM_TABLE_M[i - 1]);
        return RPM_TABLE_RPM[i - 1] + f * (RPM_TABLE_RPM[i] - RPM_TABLE_RPM[i - 1]);
    }

    // ================= Shooter setup (only written into the RPM Test's settings file, so each log says what was fitted) ==
    static final String BACKSPIN_PULLEYS = "36T->30T";   // 2026-12-17 (was 36T->24T). Change when the pulleys change.
    static final String FLYWHEEL_MASS = "coin disk on the motor-side shaft (since 16 Dec)";
    // ================= Flywheel control switches (2026-12-16) =================
    // Switches 1-4 OFF = exactly how the flywheel ran in the 16 Dec RPM test (kP 0.0005, no battery correction, gate opens
    // at or above target, shots counted from rpm dips). Test the belt fix like that first, then switch these on ONE AT
    // A TIME, so you can see what each one does. Suggested order: 1 -> 2 -> 3 -> 4.
    /** 1. kF corrected for the battery: feedforward = SHOOTER_KF_12V x target x 12 / battery volts. A full battery
     *  (13.9 V) then no longer makes the flywheel spin ~7% too fast before the first shot. */
    static final boolean FLYWHEEL_VOLTAGE_COMP = true;
    /** 2. Stronger kP (SHOOTER_KP_STRONG instead of SHOOTER_KP_OLD). It also brakes down to -SHOOTER_MAX_BRAKE, and the
     *  gate then waits until the rpm is within 2% above OR below the target (not just "at or above"). */
    static final boolean FLYWHEEL_STRONG_KP = true;
    /** 3. Full power during a volley: from the moment the gate opens, whenever the rpm is more than FEED_BOOST_FRAC
     *  below target, the motor gets 100%. Stays on after the gate closes until the rpm is back, ready for the next volley. */
    static final boolean FLYWHEEL_FEED_BOOST = true;
    /** 4. Count shots by time instead of by rpm dips. With the coin flywheel the 4 balls make ONE smooth dip, so the
     *  dip counter sees 1 shot per volley. By time: VOLLEY_FEED_S after the feed starts, the volley is done (unless the
     *  4th-ball sensor still sees a ball), then the kicker (if KICK_AFTER_TIMED_VOLLEY) and "empty". */
    static final boolean SHOTS_BY_TIME = false;
    /** 5. Intake keeps running while shooting (Eva 2026-12-16; before, it paused). A full robot still reverses the
     *  intake until ball 4 has moved past the sensor, so it never takes a 5th ball. false = pause while shooting. */
    static final boolean INTAKE_WHILE_SHOOTING = true;
    /** 6. Early kick (2026-12-18, TEST IT FIRST in the RPM Test). 17 Dec: balls 1-3 leave ~0.5-0.8 s after the gate
     *  opens, but the kicked 4th ball only at ~1.25 s, and the volley reads "empty" ~2 s after the gate opened.
     *  On: the kick starts EARLY_KICK_AFTER_FIRST_S after the first shot is seen (instead of waiting for a 0.25 s gap
     *  with no shot), and after the kick it is "empty" after EARLY_EMPTY_AFTER_KICK_S (instead of 0.6 s).
     *  Watch for: the paddle hitting ball 3 (it isn't out yet) or the kicked ball going short. Then raise the 0.10. */
    static final boolean EARLY_KICK = true;
    static final double EARLY_KICK_AFTER_FIRST_S = 0.10;
    static final double EARLY_EMPTY_AFTER_KICK_S = 0.3;
    /** Test OpModes send live rpm to the shot tracker on the laptop. Testing only (rule R704); New Bot never sends it. */
    static final boolean LIVE_RPM = true;

    /** Switch 1: kF for a 12.0 V battery. From the 16 Dec logs: holding a speed took 2.65-2.80 V per 1000 rpm at
     *  12.1-13.9 V, which works out to ~0.00049. Re-tune: Flywheel Tuner with switch 1 ON, kP 0, steps below. */
    static final double SHOOTER_KF_12V = 0.00069;   // 2026-12-17: scaled with SHOOTER_KF (was 0.00049)
    /** Switch 1: the battery reading is smoothed over this long, so the short dip while the motor pulls hard doesn't
     *  make the feedforward jump. */
    static final double VOLTAGE_SMOOTH_S = 0.3;
    /** Switch 2 off: the kP that ran on 16 Dec. */
    static final double SHOOTER_KP_OLD = 0.0005;
    /** Switch 3: boost (100% power) while the rpm is more than this fraction below target (0.01 = 1%). Then the normal
     *  kF + kP take over again. Overshoots after a volley -> 0.02. */
    static final double FEED_BOOST_FRAC = 0.01;
    /** Switch 4: seconds of feeding after which the volley counts as done. 16 Dec: balls leave 0.44-0.8 s after the
     *  gate opens = 0.25-0.6 s after the feed starts (the gate takes GATE_MOVE_S). Balls left behind -> raise. */
    static final double VOLLEY_FEED_S = 0.8;
    /** Switch 4: if the 4th-ball sensor still sees a ball after VOLLEY_FEED_S, keep feeding up to this long. */
    static final double VOLLEY_FEED_MAX_S = 1.5;
    /** Switch 4: kick once after the timed volley. The 15/16 Dec tests showed the kicker never pushed a ball (all 4
     *  were already out), so false saves ~0.9 s per volley. Keep true until you've seen it isn't needed. */
    static final boolean KICK_AFTER_TIMED_VOLLEY = true;

    // ---- Flywheel speed controller: power = kF x target + kP x error (speeds in encoder ticks/s, 28 per motor turn) ----
    // kF does most of the work: it is the power the flywheel needs to hold a speed, per tick/s. kP only fixes what kF
    // gets wrong (battery, friction). Power may go down to -SHOOTER_MAX_BRAKE, so the flywheel can slow down quickly
    // too (going from the far to the normal speed, or an overshoot).
    //
    // HOW TO RE-TUNE kF (do it again once the heavy coin flywheel is fitted, on a charged battery):
    //   1. "New Bot Flywheel Tuner": set kP to 0 (R1 picks the gain, D-pad down lowers it), flywheel on (A).
    //   2. Wait until the rpm stops changing (the coin flywheel needs a few seconds), read rpm / target.
    //   3. new kF = old kF x target / rpm. Example 2026-12-15: 3570 real for 3420 target -> 0.00048 x 3420/3570 = 0.00046.
    //   4. Check it at the far speed too. If one kF can't hit both, note both values here.
    //   5. Put kP back to SHOOTER_KP.
    /** NOTE 2026-12-15: about 4% too high (3570 real for 3420 target). Left as is on purpose, because kP now corrects
     *  most of it (about 1% left). Lower it to ~0.00046 at the next re-tune. */
    static final double SHOOTER_KF = 0.00064;   // 2026-12-17: was 0.00048; the wheel stalled at 2450 of 2870 rpm at 0.74 power (more load)
    /** Was 0.0005: far too weak, the flywheel ran 150 rpm (4%) fast. 0.002 = 4x the feedforward's own gain
     *  (kP/kF ~ 4): fixes 4/5 of any kF error, and an rpm dip after a shot recovers ~5x faster than without kP.
     *  Stable for the heavy coin flywheel too: more inertia makes this loop calmer, not shakier (it just spins up and
     *  recovers more slowly, ~2-3 s from 0). If the rpm reading wobbles more than ~1% when nothing happens -> 0.0015.
     *  Keep it below ~0.004 with today's light flywheel (loop delay makes it hunt). */
    static final double SHOOTER_KP_STRONG = 0.002;   // switch 2 on. NOTE: never ran on the robot before 16 Dec's code
    /** The kP actually used (picked by switch 2). */
    static final double SHOOTER_KP = FLYWHEEL_STRONG_KP ? SHOOTER_KP_STRONG : SHOOTER_KP_OLD;
    /** Keep 0 for now: with a 2-3 s spin-up an integral piles up and makes the coin flywheel overshoot. */
    static final double SHOOTER_KI = 0.0;
    static final double SHOOTER_KD = 0.0;
    /** Most negative power the controller may use to slow the flywheel down. Not -1: reversing a fast heavy wheel
     *  hard gives big current spikes (brownouts). */
    static final double SHOOTER_MAX_BRAKE = 0.3;
    /** The gate only opens when the rpm is within this fraction of the target, above or below (0.02 = 2%). */
    static final double SHOOTER_READY_FRAC = 0.02;
    /** NOT USED any more (2026-12-15): once a volley starts, the rpm never pauses it. Kept so older code still compiles. */
    static final boolean VOLLEY_WAIT_FOR_RPM = false;

    // ================= Ball detection =================
    static final double BALL_MARGIN_A  = 0.35;     // TUNE: intake current this much above normal = a ball came in
    static final double FULL_DISTANCE_MM = 30;     // "PD" closer than this = ball 4. 2026-12-10: ball ~6 mm, empty ~60 mm (60 was too close to empty)
    static final double FULL_DELAY_S   = 0.5;      // ball 4 seen this long -> intake reverses
    static final double TRANSFER_RUN_S = 2.0;      // transfer runs this long after each ball (was 1.5, already at full power)
}
