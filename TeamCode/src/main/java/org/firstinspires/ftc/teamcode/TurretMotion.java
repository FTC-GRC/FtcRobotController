package org.firstinspires.ftc.teamcode;

/**
 * Turns "the turret should point at aimDeg" into a smooth servo command (no hardware in here, so it can be simulated).
 *
 * 1. Picks which way round to go. The turret can go a bit past straight-back on both sides, so +/-180 overlaps: an aim
 *    just behind the robot stays on the side it was on, instead of flipping a full turn back and forth.
 * 2. Limits speed and acceleration. The command speeds up, slows down and changes direction gradually, so the gears
 *    never get a sudden kick (there is no turret encoder: a skipped tooth makes every aim after it wrong).
 *
 * Angles: robot-relative degrees, counter-clockwise from above, 0 = forward.
 *
 * How it is used (TurretServo does this every loop):
 *   auto-aim:  motion.track(aimDeg, dt)   then send motion.getCmdDeg() to the servo
 *   by hand:   motion.manual(-1/0/+1, speed, dt)
 * Words used below:
 *   aim   = where the turret should point right now, from the odometry (-180..180, it wraps around).
 *   goal  = the same direction, but written as the turret angle we will actually go to (-188..188, no wrapping).
 *           Example: aim -175 can be goal -175 or goal +185. Which one depends on where we already are.
 *   cmd   = the angle we send to the servo this loop. It moves toward the goal, but never faster than maxSpeed and
 *           never speeding up or braking harder than maxAccel. vel is how fast cmd is moving (deg/s).
 */
class TurretMotion {
    static final double GAIN = 10.0;             // 1/s, how hard it closes the last few degrees
    static final double AIM_SPEED_TAU_S = 0.05;  // smoothing of the measured aim speed
    static final double MAX_AIM_SPEED = 720.0;   // faster than this = the aim jumped (other cell), not a real turn

    private final double min, max, maxSpeed, maxAccel;
    private double cmd = 0, vel = 0, goal = 0, lastAim = 0, aimSpeed = 0;   // see "Words used" above; start at 0 = forward
    private boolean haveAim = false;

    TurretMotion(double min, double max, double maxSpeed, double maxAccel) {
        this.min = min; this.max = max; this.maxSpeed = maxSpeed; this.maxAccel = maxAccel;
    }

    /** Auto-aim: move toward aimDeg (any wrap). dt = seconds since the last call. */
    void track(double aimDeg, double dt) {
        // 1. How fast is the aim moving? (Example: the robot turns left at 90 deg/s, so the aim moves right at
        //    90 deg/s.) Adding this speed lets the turret keep up while turning, instead of always trailing behind.
        //    A huge jump (switching to the other cell) is not a turn, so it is ignored here: step 3 handles it.
        double raw = haveAim ? wrapDeg(aimDeg - lastAim) / dt : 0;
        if (Math.abs(raw) > MAX_AIM_SPEED) raw = 0;
        aimSpeed += (raw - aimSpeed) * Math.min(1, dt / AIM_SPEED_TAU_S);
        lastAim = aimDeg;
        haveAim = true;
        // 2. Pick the goal. Compare with the previous GOAL, not with where the turret is now: once it has decided to
        //    go the long way round, it finishes that move instead of changing its mind halfway (that was the bug that
        //    made it spin back and forth when the HIVE was straight behind the robot).
        goal = chooseWithinLimits(aimDeg, goal);
        // 3. Speed we want = speed to close the gap (slowing down near the goal) + the aim's own speed from step 1.
        step(approach(goal - cmd) + aimSpeed, maxSpeed, dt);
    }

    /** By hand: direction -1 / 0 / +1 (right / stop / left). Also used with 0 to hold still.
     *  It still speeds up and brakes smoothly. goal follows cmd, so switching back to auto-aim starts from here. */
    void manual(double direction, double speed, double dt) {
        step(Math.signum(direction) * speed, speed, dt);
        goal = cmd;
        haveAim = false;
        aimSpeed = 0;
    }

    /**
     * Speed to use when 'err' degrees from where we want to stop. Far away: as fast as we can and still brake in time
     * (v = sqrt(2 * accel * distance), the same rule as braking a car). Close by (the last few degrees): a gentle
     * GAIN x err, so it settles without wobbling. The two parts meet smoothly at 'linear' degrees. Sign follows err.
     */
    private double approach(double err) {
        double e = Math.abs(err), linear = maxAccel / (GAIN * GAIN);
        double v = e <= linear ? GAIN * e : Math.sqrt(2 * maxAccel * (e - linear / 2));
        return Math.signum(err) * v;
    }

    /** Moves cmd one loop: speed toward wantVel by at most maxAccel x dt, never past the turret's limits. */
    private void step(double wantVel, double speedLimit, double dt) {
        wantVel = clip(wantVel, -speedLimit, speedLimit);
        wantVel = clip(wantVel, approach(min - cmd), approach(max - cmd));   // brake in time for the ends
        vel += clip(wantVel - vel, -maxAccel * dt, maxAccel * dt);
        cmd += vel * dt;
        // Safety net: hard stop exactly at the limit (normally the braking above already prevents this)
        if (cmd >= max) { cmd = max; vel = Math.min(vel, 0); }
        if (cmd <= min) { cmd = min; vel = Math.max(vel, 0); }
    }

    /**
     * The same direction can be reached as aim, aim + 360 or aim - 360. Keep the ones inside [min, max] and return the
     * one closest to 'near'. Because the range is MORE than 360 deg (-188..188), the area just behind the robot can be
     * reached both ways, so small wobbles there never force a switch. If none fits (only if the limits are set to less
     * than 360 deg in total), stop at the limit closest to the aim.
     */
    private double chooseWithinLimits(double aim, double near) {
        double best = Double.NaN;
        for (int k = -1; k <= 1; k++) {
            double c = aim + 360.0 * k;
            if (c < min || c > max) continue;
            if (Double.isNaN(best) || Math.abs(c - near) < Math.abs(best - near)) best = c;
        }
        if (!Double.isNaN(best)) return best;
        return Math.abs(wrapDeg(aim - min)) < Math.abs(wrapDeg(aim - max)) ? min : max;
    }

    /** Any angle -> the same direction as -180..180. */
    static double wrapDeg(double d) {
        d = d % 360.0;
        if (d > 180) d -= 360;
        if (d <= -180) d += 360;
        return d;
    }

    private static double clip(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }

    double getCmdDeg()   { return cmd; }
    double getGoalDeg()  { return goal; }
    double getSpeed()    { return vel; }
    /** Degrees still to go. */
    double getErrorDeg() { return goal - cmd; }
}
