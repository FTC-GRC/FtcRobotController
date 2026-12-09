package org.firstinspires.ftc.teamcode;

/**
 * Where the HIVE cell is, where the robot starts, and which turret angle points at the cell.
 * Same numbers as the New Bot code on GitHub (Field in Turret.java, TurretServo, commit ae8052d).
 *
 * Field (inches): origin = audience-left corner, x toward the blue wall, y away from the audience.
 * Angles: counter-clockwise from above. Robot heading 0 = facing +x. Turret 0 = forward, +90 = left.
 */
class HiveAim {
    enum Alliance { RED, BLUE }

    static final double SIZE_IN = 144.0;

    // HIVE cell centres (from the manual figures, +/- 1 in)
    static final double RED_HIVE_X      = 59.25;
    static final double CELL_AUDIENCE_Y = 72.0 - (42.9 / 2 - 6.0);   // 56.55
    static final double CELL_FAR_Y      = 72.0 + (42.9 / 2 - 6.0);   // 87.45

    // START POSE (RED): back of the robot against the red alliance wall (x = 0), facing the HIVE (+x),
    // robot's right side touching the FLOWER on that wall (y = 48). These are the drivetrain centre coordinates.
    static final double ROBOT_BACK_TO_CENTRE_IN = 188.5 / 25.4;   // 7.42 in (CAD)
    static final double ROBOT_SIDE_TO_CENTRE_IN = 223.0 / 25.4;   // 8.78 in (CAD)
    static final double FLOWER_HALF_WIDTH_IN    = 4.0;            // TODO measure: FLOWER centre to the edge the robot touches
    static final double RED_START_X = ROBOT_BACK_TO_CENTRE_IN;
    static final double RED_START_Y = 48.0 + FLOWER_HALF_WIDTH_IN + ROBOT_SIDE_TO_CENTRE_IN;

    // Turret axis relative to the drivetrain centre (CAD plan 2026-12-05). If the turret is still at the old
    // place (Top Plate d28 87.2), use -74.55.
    static final double TURRET_OFFSET_FORWARD_IN = -54.55 / 25.4;
    static final double TURRET_OFFSET_LEFT_IN    = 0.0;

    static double startX(Alliance a)          { return a == Alliance.RED ? RED_START_X : SIZE_IN - RED_START_X; }
    static double startY(Alliance a)          { return a == Alliance.RED ? RED_START_Y : SIZE_IN - RED_START_Y; }
    static double startHeadingDeg(Alliance a) { return a == Alliance.RED ? 0 : 180; }

    static double cellX(Alliance a)              { return a == Alliance.RED ? RED_HIVE_X : SIZE_IN - RED_HIVE_X; }
    static double cellY(boolean far)             { return far ? CELL_FAR_Y : CELL_AUDIENCE_Y; }
    /** Upward-facing cell at the start of the match: RED = audience side, BLUE = far side. */
    static boolean startCellIsFar(Alliance a)    { return a == Alliance.BLUE; }

    /** Turret angle (deg, robot-relative, -180..180) that points at the cell, from the robot pose. */
    static double turretAngleDeg(Alliance a, boolean far, double xIn, double yIn, double headingRad) {
        double cos = Math.cos(headingRad), sin = Math.sin(headingRad);
        double tx = xIn + TURRET_OFFSET_FORWARD_IN * cos - TURRET_OFFSET_LEFT_IN * sin;
        double ty = yIn + TURRET_OFFSET_FORWARD_IN * sin + TURRET_OFFSET_LEFT_IN * cos;
        double dx = cellX(a) - tx;
        double dy = cellY(far) - ty;
        return wrapDeg(Math.toDegrees(Math.atan2(dy, dx) - headingRad));
    }

    static double distanceIn(Alliance a, boolean far, double xIn, double yIn) {
        return Math.hypot(cellX(a) - xIn, cellY(far) - yIn);
    }

    /** Of aim, aim +/- 360: the one inside the limits closest to the current angle (no cable wind-up). */
    static double chooseWithinLimits(double aim, double current, double maxDeg) {
        double best = Double.NaN;
        for (int k = -1; k <= 1; k++) {
            double c = aim + 360.0 * k;
            if (c < -maxDeg || c > maxDeg) continue;
            if (Double.isNaN(best) || Math.abs(c - current) < Math.abs(best - current)) best = c;
        }
        return Double.isNaN(best) ? Math.max(-maxDeg, Math.min(maxDeg, aim)) : best;
    }

    static double wrapDeg(double d) {
        d = d % 360.0;
        if (d > 180) d -= 360;
        if (d <= -180) d += 360;
        return d;
    }
}
