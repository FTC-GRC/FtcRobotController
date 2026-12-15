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
    /** Normal speed: every distance up to FAR_SHOT_M, and also whenever odometry fails (distance unknown).
     *  2026-12-15: was 3420, but the logs showed the flywheel really ran ~3570 at that target (kF ~4% too high and a
     *  weak kP). The shots were tuned at that REAL speed. Now that kP actually holds the target, the target is set to
     *  the real speed, so the shots stay the same. Change it only if the shots need it. */
    static final double SHOOTER_RPM = 3570;
    /** Speed for long shots, further than FAR_SHOT_M. Needs about 92% motor power: on a low battery it may not get
     *  up to speed, and then the robot waits and doesn't shoot. */
    static final double SHOOTER_RPM_FAR = 4100;   // CHECK: with the old weak kP it probably also ran a bit faster than
                                                  // 4100. Not measured, so left as it was; re-check the long shot.
    static final double FAR_SHOT_M = 2.0;
    /** Coming back in, it only drops to SHOOTER_RPM below FAR_SHOT_M minus this, so odometry jitter right at 2.0 m
     *  doesn't make the flywheel speed jump back and forth. */
    static final double FAR_SHOT_MARGIN_M = 0.05;

    /** Flywheel rpm for this distance. wasFar = whether the last loop used the far speed (for the margin above).
     *  Example: 1.65 m -> 3570. 2.3 m -> 4100. Driving back in from 2.3 m, it stays 4100 until below 1.95 m. */
    static double shooterRpm(double distanceM, boolean wasFar) {
        boolean far = distanceM > (wasFar ? FAR_SHOT_M - FAR_SHOT_MARGIN_M : FAR_SHOT_M);
        return far ? SHOOTER_RPM_FAR : SHOOTER_RPM;
    }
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
    static final double SHOOTER_KF = 0.00048;
    /** Was 0.0005: far too weak, the flywheel ran 150 rpm (4%) fast. 0.002 = 4x the feedforward's own gain
     *  (kP/kF ~ 4): fixes 4/5 of any kF error, and an rpm dip after a shot recovers ~5x faster than without kP.
     *  Stable for the heavy coin flywheel too: more inertia makes this loop calmer, not shakier (it just spins up and
     *  recovers more slowly, ~2-3 s from 0). If the rpm reading wobbles more than ~1% when nothing happens -> 0.0015.
     *  Keep it below ~0.004 with today's light flywheel (loop delay makes it hunt). */
    static final double SHOOTER_KP = 0.002;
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
