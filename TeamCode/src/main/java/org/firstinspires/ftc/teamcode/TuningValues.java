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
    static final double TURRET_MIN_DEG = -180.0;   // TUNE: cable limit to the right
    static final double TURRET_MAX_DEG = 180.0;    // TUNE: cable limit to the left
    static final double TURRET_DEG_PER_S = 200.0;  // MEASURE: Servo Tuner, Y jumps 0 -> 180 deg; 180 / seconds it took
    static final double TURRET_SETTLE_S = 0.15;    // extra wait after the turret "arrives", before shooting
    static final boolean TURRET_REVERSED = false;  // set true if +deg turns the turret RIGHT instead of left
    /** Auto-aim aims this far ahead (pose + speed x time), so the turret doesn't trail while driving (BWLL, 2026-12-09).
     *  Still lags while moving -> raise. Overshoots when the robot stops -> lower. */
    static final double AIM_LEAD_S = 0.15;

    // ================= Shooter flywheel "PS" =================
    static final double SHOOTER_RPM = 3300;        // Eva 2026-12-10: a little higher than 3200
    static final double SHOOTER_KF = 0.00048;      // was 0.00051 (old robot): new robot ran ~200 rpm too fast. Fine-tune in the Flywheel Tuner
    static final double SHOOTER_KP = 0.0005;
    static final double SHOOTER_KI = 0.0;
    static final double SHOOTER_KD = 0.0;
    /** false = a volley never waits for the rpm (Eva: all 4 out quickly). true = pause the feed when rpm sags 8%. */
    static final boolean VOLLEY_WAIT_FOR_RPM = false;

    // ================= Ball detection =================
    static final double BALL_MARGIN_A  = 0.35;     // TUNE: intake current this much above normal = a ball came in
    static final double FULL_DISTANCE_MM = 30;     // "PD" closer than this = ball 4. 2026-12-10: ball ~6 mm, empty ~60 mm (60 was too close to empty)
    static final double FULL_DELAY_S   = 0.5;      // ball 4 seen this long -> intake reverses
    static final double TRANSFER_RUN_S = 2.0;      // transfer runs this long after each ball (was 1.5, already at full power)
}
