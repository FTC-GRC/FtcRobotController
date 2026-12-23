package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Finds the right flywheel rpm for each distance, with real 4-ball volleys.
 *
 * Everything works like the "New Bot" match TeleOp (driving, intake, transfer, gate, kicker, turret auto-aim, the
 * automatic cell choice), with one difference: the flywheel runs at the TEST rpm you set, not at 3420 / 4100.
 *
 * How to test:
 *   1. INIT: D-pad left = red, right = blue. Robot on the start spot, shooter forward. Press START.
 *   2. Drive to a spot. Telemetry shows the distance to the cell (turret centre to the cell's lip).
 *   3. Set the test rpm (gamepad 1 D-pad), load 4 balls, hold R2 for the volley.
 *   4. Someone watching the HIVE says what each of the 4 balls did. Gamepad 1 marks them, IN ORDER (1st ball first):
 *        X = IN     B = SHORT (too low / hit the front)     Y = LONG (too far / over the back)
 *      After the 4th mark the volley is saved. Mistake? L2 = clear the marks of this volley.
 *   5. Repeat: a few volleys per rpm, then change rpm or distance.
 * Two files per run in /sdcard/FIRST/rpm_tests/:
 *   rpm_<date>_<time>.csv        one line per volley (distance, rpm, in / short / long, ...)
 *   rpm_<date>_<time>_balls.csv  one line per ball: battery voltage and flywheel rpm just before and while that ball
 *                                was shot, the flywheel current (how hard the wheel had to push the ball), whether the
 *                                kicker had to lift it, and its mark. Balls are matched to marks in order: 1st ball first.
 *   rpm_<date>_<time>_trace.csv  every loop while the gate is open: time, rpm, voltage, current, loop time. The per-ball
 *                                file relies on the robot spotting each ball from a speed dip, which can miss balls in
 *                                a fast volley. From this trace every ball can be found afterwards, and it shows how
 *                                fast the flywheel recovers between balls.
 * Copy it off with Android Studio's Device Explorer, or: adb pull /sdcard/FIRST/rpm_tests
 * The Driver Station also shows the results per rpm, so you can read them off during the test.
 *
 * Gamepad 1                                     Gamepad 2 (same as the match)
 *   sticks, A, Back   drive (as in the match)     Y          auto-aim on/off
 *   R2 (hold)         shoot the volley            L1 / R1    force the left / right cell (hold)
 *   R1                intake pause / resume       right stick aim trim
 *   L1 (hold)         spit out                    A          auto-transfer on/off
 *   D-pad up / down   test rpm +25 / -25          B (hold)   transfer backwards
 *   D-pad right / left test rpm +100 / -100       Back       re-localize on the start spot
 *   right stick press test rpm = the rpm table's value for where the robot stands
 *   X / B / Y         mark a ball IN / SHORT / LONG
 *   L2                clear this volley's marks
 */
@TeleOp(name = "New Bot RPM Test", group = "Test")
public class NewBotRpmTest extends OpMode {
    static final double RPM_SMALL_STEP = 25, RPM_BIG_STEP = 100;
    static final double MIN_RPM = 2000, MAX_RPM = 5000;
    static final int BALLS_PER_VOLLEY = 4;

    private final Control control = new Control();
    private Drive drive;
    private PollenSystem pollen;
    private TurretServo turret;
    private VoltageSensor battery;

    private Field.Alliance alliance = Field.Alliance.RED;
    private final ElapsedTime initTimer = new ElapsedTime();
    private final ElapsedTime runTimer = new ElapsedTime();
    private boolean startPoseSet = false;
    private double testRpm = 2550;   // starting test rpm (Eva 2026-12-17)

    /** true = "New Bot Match Test": turret auto-aim and rpm from the distance like the match TeleOp, same logging. */
    protected boolean matchMode() { return false; }

    // Button edges
    private boolean last1R1, last2A, last2Y, last2Back, lastUp, lastDown, lastLeft, lastRight, lastX, lastB, lastYb, lastL2, lastRS;

    // ---- The volley being marked ----
    // Filled in the moment the gate opens, so the distance and rpm are the ones the balls were really shot with.
    private boolean wasVolley = false, haveVolley = false;
    private int volleyNo = 0, shotsAtStart = 0;
    private String vClock = "";   // clock time the gate opened, to match the volley to a phone video's own time
    private double vT, vDist, vX, vY, vHeading, vTargetRpm, vRpmAtOpen, vVolts;
    private boolean vFar;
    private int marksIn = 0, marksShort = 0, marksLong = 0;
    private final StringBuilder markOrder = new StringBuilder();   // e.g. "IISL" = ball 1 in, 2 in, 3 short, 4 long

    // ---- Each ball of the volley ----
    // A shot is detected when the flywheel rpm dips (PollenSystem counts it). Per ball we keep: the time, the highest
    // rpm and voltage just BEFORE it (since the previous ball), and the lowest rpm and voltage WHILE it was shot (until
    // the next ball). The voltage drops while the motor works hard to speed back up, so the lowest matters.
    // ampsPeak: highest flywheel current while the ball was shot. A ball that is gripped well makes the motor work
    // hard for a moment; a ball that slips makes a smaller peak and comes out slower.
    // kicked: the kicker went up just before this ball (the ball was stuck below the feed wheels).
    private static class Ball { double t, rpmBefore, voltsBefore, rpmLowest = 1e9, voltsLowest = 1e9, ampsPeak = 0; boolean kicked; }
    private final List<Ball> balls = new ArrayList<>();
    private double sinceBallMaxRpm = 0, sinceBallMaxVolts = 0, sinceBallMaxAmps = 0;
    private boolean sinceBallKicked = false;
    private int lastShots = 0;
    static final double TRACE_MIN_S = 3.0;   // trace at least this long after the gate opens (shows the recovery)
    private boolean wasLogging = false;

    // ---- Results ----
    private final Map<Integer, int[]> perRpm = new TreeMap<>();   // rpm -> {in, short, long, volleys}
    private final List<String> recent = new ArrayList<>();
    // (marks also come out per ball in the _balls file, in the order they were pressed)
    private BufferedWriter csv, ballCsv, traceCsv;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0, loopMsAvg = 0;   // how long one loop takes (reading current and voltage makes it longer)
    private String csvName = "", fileError = null;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        drive  = new Drive(hardwareMap);
        pollen = new PollenSystem(hardwareMap);
        turret = new TurretServo(hardwareMap, alliance);
        battery = hardwareMap.voltageSensor.iterator().next();
        openFile();
        initTimer.reset();
    }

    @Override
    public void init_loop() {
        Field.Alliance before = alliance;
        if (gamepad1.dpad_left  || gamepad2.dpad_left)  alliance = Field.Alliance.RED;
        if (gamepad1.dpad_right || gamepad2.dpad_right) alliance = Field.Alliance.BLUE;
        if (alliance != before) { startPoseSet = false; turret.setAlliance(alliance); }
        if (!startPoseSet && initTimer.seconds() > 0.5) { drive.setStartPose(alliance); startPoseSet = true; }
        drive.updateOdometryOnly();

        telemetry.addLine(matchMode() ? "MATCH TEST: auto-aim + rpm from the table, volleys are logged" : "RPM TEST for 4-ball volleys");
        telemetry.addData("Alliance", "%s   (D-pad LEFT = red, RIGHT = blue)", alliance);
        telemetry.addLine("Robot on the START SPOT, shooter pointing FORWARD.");
        telemetry.addData("Pinpoint", drive.getStatus());
        telemetry.addLine(fileError != null ? "! Can't save results: " + fileError : "Saves to " + csvName);
        telemetry.update();
    }

    @Override
    public void start() {
        if (!startPoseSet) { drive.setStartPose(alliance); startPoseSet = true; }
        drive.start();
        pollen.start();
        pollen.setFastFeedLogging(true);   // skip the 4th-ball sensor while feeding: faster loop, better rpm trace
        pollen.setIntakeOn(true);
        pollen.setAutoTransfer(true);
        turret.setAutoAim(matchMode());   // RPM test: turret stays pointing forward the whole time (irregular field)
        turret.start();
        if (TuningValues.LIVE_RPM) LiveRpm.start();
        runTimer.reset();
    }

    @Override
    public void loop() {
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        loopMsAvg += 0.05 * (loopMs - loopMsAvg);
        control.update(gamepad1, gamepad2);
        drive.update(control);

        // ---- Test rpm (gamepad 1 D-pad) ----
        if (gamepad1.dpad_up && !lastUp)       testRpm += RPM_SMALL_STEP;
        if (gamepad1.dpad_down && !lastDown)   testRpm -= RPM_SMALL_STEP;
        if (gamepad1.dpad_right && !lastRight) testRpm += RPM_BIG_STEP;
        if (gamepad1.dpad_left && !lastLeft)   testRpm -= RPM_BIG_STEP;
        testRpm = Range.clip(testRpm, MIN_RPM, MAX_RPM);
        lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down; lastRight = gamepad1.dpad_right; lastLeft = gamepad1.dpad_left;
        // Right stick press: test rpm = what the rpm table says for this distance (rounded to 5), as a starting point
        if (gamepad1.right_stick_button && !lastRS && drive.isPoseOk())
            testRpm = Range.clip(5 * Math.round(TuningValues.tableRpm(turret.getLipDistanceM()) / 5), MIN_RPM, MAX_RPM);
        lastRS = gamepad1.right_stick_button;

        // ---- Same as the match TeleOp ----
        if (gamepad1.right_bumper && !last1R1) pollen.setIntakeOn(!pollen.isIntakeOn());
        last1R1 = gamepad1.right_bumper;
        // Gamepad 2 R2 = override, as in the match TeleOp: shoots at once, skipping the rpm and turret-ready checks
        boolean override = gamepad2.right_trigger > 0.5;
        boolean shoot = gamepad1.right_trigger > 0.5 || override;
        boolean spitOut = gamepad1.left_bumper;
        if (gamepad2.a && !last2A) { pollen.setAutoTransfer(!pollen.isAutoTransfer()); buzz(); }
        if (gamepad2.y && !last2Y) buzz();
        if (gamepad2.back && !last2Back) { drive.setStartPose(alliance); buzz(); }
        last2A = gamepad2.a; last2Y = gamepad2.y; last2Back = gamepad2.back;

        boolean leftIsFar = alliance == Field.Alliance.RED;
        boolean far      = leftIsFar ? gamepad2.left_bumper  : gamepad2.right_bumper;
        boolean audience = leftIsFar ? gamepad2.right_bumper : gamepad2.left_bumper;
        double manual = (gamepad2.dpad_left ? 1 : 0) - (gamepad2.dpad_right ? 1 : 0);
        double lead = TuningValues.AIM_LEAD_S;
        // Match test: the turret works as in the match. RPM test: locked forward (Y, D-pad and trim do nothing).
        boolean match = matchMode();
        turret.update(match && gamepad2.y, far, audience, pollen.isVolley(), match ? manual : 0,
                match ? control.trim : 0, !match || control.trimReset, alliance,
                drive.getXIn() + drive.getVelXIn() * lead, drive.getYIn() + drive.getVelYIn() * lead,
                drive.getHeadingRad() + drive.getTurnRateRad() * lead, drive.isPoseOk());

        // Match test: rpm from the distance, as in the match (D-pad ignored). RPM test: always the test rpm.
        if (match) testRpm = drive.isPoseOk()
                ? TuningValues.shooterRpm(turret.getLipDistanceM(), testRpm == TuningValues.SHOOTER_RPM_FAR)
                : TuningValues.SHOOTER_RPM;
        pollen.flywheel.setTargetRpm(testRpm);
        pollen.setForceShoot(override);
        pollen.update(shoot, turret.isReady(), spitOut, gamepad2.b);
        // Live rpm for the shot tracker: only numbers already read this loop, no extra hub reads
        LiveRpm.add(pollen.isVolley(), pollen.flywheel.getTargetRpm(), pollen.flywheel.getRpm(),
                pollen.flywheel.getVolts(), pollen.getShots(), pollen.getState());

        // ---- A new volley starts the moment the gate opens: remember how it was shot ----
        boolean volley = pollen.isVolley();
        if (volley && !wasVolley) {
            if (haveVolley) saveVolley();   // previous one wasn't fully marked: save it anyway (numbers without marks)
            haveVolley = true;
            volleyNo++;
            marksIn = marksShort = marksLong = 0;
            markOrder.setLength(0);
            balls.clear();
            sinceBallMaxRpm = 0; sinceBallMaxVolts = 0; sinceBallMaxAmps = 0; sinceBallKicked = false;
            shotsAtStart = pollen.getShots();
            lastShots = shotsAtStart;
            vT = runTimer.seconds();
            vClock = new SimpleDateFormat("HH:mm:ss.SSS", Locale.US).format(new Date());
            vDist = turret.getLipDistanceM();
            vX = drive.getXIn(); vY = drive.getYIn(); vHeading = Math.toDegrees(drive.getHeadingRad());
            vTargetRpm = testRpm;
            vRpmAtOpen = pollen.flywheel.getRpm();
            vVolts = battery.getVoltage();
            vFar = turret.isTargetFar();
        }
        wasVolley = volley;
        // The trace keeps going for at least TRACE_MIN_S after the gate opened, also after it closed, so the log shows
        // how long the flywheel takes to get back to speed (and when the boost stops).
        boolean logging = haveVolley && (volley || runTimer.seconds() - vT < TRACE_MIN_S);
        if (!logging && wasLogging && traceCsv != null) {
            try { traceCsv.flush(); } catch (IOException e) { fileError = e.getMessage(); }
        }
        wasLogging = logging;

        // ---- Per ball: voltage and rpm around every detected shot (gate open, plus the recovery after it) ----
        if (logging) {
            double volts = volts(), rpmNow = pollen.flywheel.getRpm(), amps = pollen.flywheel.getCurrentAmps();
            if (pollen.getState() == PollenSystem.Shot.KICK_UP) sinceBallKicked = true;
            if (pollen.getShots() > lastShots) {          // a ball just went out
                lastShots = pollen.getShots();
                Ball b = new Ball();
                b.t = runTimer.seconds() - vT;
                b.rpmBefore = sinceBallMaxRpm;
                b.voltsBefore = sinceBallMaxVolts;
                b.ampsPeak = Math.max(sinceBallMaxAmps, amps);   // the push starts just before the dip is seen
                b.kicked = sinceBallKicked;
                balls.add(b);
                sinceBallMaxRpm = 0; sinceBallMaxVolts = 0; sinceBallMaxAmps = 0; sinceBallKicked = false;
            }
            if (!balls.isEmpty()) {                       // the latest ball: lowest values until the next one
                Ball b = balls.get(balls.size() - 1);
                b.rpmLowest = Math.min(b.rpmLowest, rpmNow);
                b.voltsLowest = Math.min(b.voltsLowest, volts);
                b.ampsPeak = Math.max(b.ampsPeak, amps);
            }
            sinceBallMaxRpm = Math.max(sinceBallMaxRpm, rpmNow);
            sinceBallMaxVolts = Math.max(sinceBallMaxVolts, volts);
            sinceBallMaxAmps = Math.max(sinceBallMaxAmps, amps);
            writeTrace(String.format(Locale.US, "%d,%.3f,%.0f,%.0f,%.2f,%.2f,%.1f,%d,%s,%.2f,%d,%.2f,%d", volleyNo, runTimer.seconds() - vT,
                    testRpm, rpmNow, volts, amps, loopMs, pollen.getShots() - shotsAtStart, pollen.getState(),
                    pollen.flywheel.getPower(), pollen.flywheel.isBoosting() ? 1 : 0, pollen.flywheel.getVolts(),
                    pollen.getBallCount()));
        }

        // ---- Marking the 4 balls (gamepad 1 X / B / Y, L2 = clear) ----
        if (haveVolley) {
            if (gamepad1.x && !lastX)  { marksIn++;    markOrder.append('I'); marked(); }
            if (gamepad1.b && !lastB)  { marksShort++; markOrder.append('S'); marked(); }
            if (gamepad1.y && !lastYb) { marksLong++;  markOrder.append('L'); marked(); }
            boolean l2 = gamepad1.left_trigger > 0.5;
            if (l2 && !lastL2) { marksIn = marksShort = marksLong = 0; markOrder.setLength(0); }
            lastL2 = l2;
        }
        lastX = gamepad1.x; lastB = gamepad1.b; lastYb = gamepad1.y;

        showTelemetry();
    }

    private int marksTotal() { return marksIn + marksShort + marksLong; }

    /** After every mark: once all 4 balls are marked, the volley is saved. */
    private void marked() {
        gamepad1.rumble(100);
        if (marksTotal() >= BALLS_PER_VOLLEY) saveVolley();
    }

    private void saveVolley() {
        // Match test: the rpm follows the distance, so group the results in steps of 25 rpm
        int key = matchMode() ? (int) (25 * Math.round(vTargetRpm / 25)) : (int) vTargetRpm;
        int[] r = perRpm.get(key);
        if (r == null) { r = new int[4]; perRpm.put(key, r); }
        r[0] += marksIn; r[1] += marksShort; r[2] += marksLong; r[3]++;
        int shotsCounted = pollen.getShots() - shotsAtStart;
        write(String.format(Locale.US, "%d,%s,%.1f,%s,%s,%.2f,%.1f,%.1f,%.0f,%.0f,%.0f,%.0f,%d,%d,%d,%d,%d,%.2f",
                volleyNo, vClock, vT, alliance, vFar ? "far" : "audience", vDist, vX, vY, vHeading, vTargetRpm, vRpmAtOpen,
                pollen.flywheel.getLowestRpm(), marksIn, marksShort, marksLong, marksTotal(), shotsCounted, vVolts));
        // One line per ball. If the robot counted fewer shots than balls marked, the missing balls get empty numbers.
        int n = Math.max(balls.size(), markOrder.length());
        for (int i = 0; i < n; i++) {
            String mark = i < markOrder.length() ? (markOrder.charAt(i) == 'I' ? "in" : markOrder.charAt(i) == 'S' ? "short" : "long") : "";
            if (i < balls.size()) {
                Ball b = balls.get(i);
                writeBall(String.format(Locale.US, "%d,%d,%.3f,%.2f,%.0f,%.0f,%.0f,%.2f,%.2f,%.1f,%s,%s", volleyNo, i + 1, b.t, vDist,
                        vTargetRpm, b.rpmBefore, b.rpmLowest, b.voltsBefore, b.voltsLowest, b.ampsPeak,
                        b.kicked ? "yes" : "no", mark));
            } else {
                writeBall(String.format(Locale.US, "%d,%d,,%.2f,%.0f,,,,,,,%s", volleyNo, i + 1, vDist, vTargetRpm, mark));
            }
        }
        recent.add(0, String.format(Locale.US, "#%d  %.2f m  %.0f rpm:  %d in, %d short, %d long",
                volleyNo, vDist, vTargetRpm, marksIn, marksShort, marksLong));
        if (recent.size() > 4) recent.remove(recent.size() - 1);
        haveVolley = false;
        marksIn = marksShort = marksLong = 0;
        markOrder.setLength(0);
        gamepad1.rumble(400);
    }

    private static String onOff(boolean b) { return b ? "ON" : "off"; }

    private void showTelemetry() {
        Flywheel f = pollen.flywheel;
        // Volley number first and big, so it can be read off a video of the Driver Station
        telemetry.addLine(String.format(Locale.US, "=====  VOLLEY #%d  =====   %s", haveVolley ? volleyNo : volleyNo + 1,
                haveVolley ? "(mark it)" : "(next)"));
        double dist = turret.getLipDistanceM();
        telemetry.addLine(matchMode()
                ? String.format(Locale.US, "TARGET %.0f rpm from the distance · turret %s %.0f° (G2 Y = auto-aim)",
                        testRpm, turret.getStatus(), turret.getCmdDeg())
                : String.format(Locale.US, "TEST RPM %.0f   (D-pad up/down ±25, right/left ±100, right stick = table)", testRpm));
        telemetry.addLine(String.format(Locale.US, "Here %.2f m: table says %.0f rpm (only 1.40 m measured)   Test spots: %s",
                dist, TuningValues.tableRpm(dist), nearestSpot(dist)));
        telemetry.addLine(String.format(Locale.US, "Flywheel %.0f rpm %s · battery %.1f V", f.getRpm(),
                f.isReady() ? "READY" : "spinning up", volts()));
        telemetry.addLine(String.format(Locale.US, "Power %.2f%s · switches: volt comp %s, strong kP %s, boost %s, shots by %s",
                f.getPower(), f.isBoosting() ? " BOOST" : "", onOff(TuningValues.FLYWHEEL_VOLTAGE_COMP),
                onOff(TuningValues.FLYWHEEL_STRONG_KP), onOff(TuningValues.FLYWHEEL_FEED_BOOST),
                TuningValues.SHOTS_BY_TIME ? "time" : "rpm dip"));
        telemetry.addLine(String.format(Locale.US, "Loop %.0f ms (average %.0f ms)", loopMs, loopMsAvg));
        telemetry.addLine(String.format(Locale.US, "Distance to the %s cell: %.2f m   (match code would use %.0f rpm)",
                turret.isTargetFar() ? "far" : "audience", turret.getLipDistanceM(),
                TuningValues.shooterRpm(turret.getLipDistanceM(), false)));
        telemetry.addLine(String.format(Locale.US, "Balls %d / 4 · turret %s · %s", pollen.getBallCount(),
                turret.isReady() ? "on target" : "moving", pollen.getState()));
        if (pollen.getState() == PollenSystem.Shot.WAIT_READY) telemetry.addLine(String.format(Locale.US,
                "!! GATE WAITING FOR: %s%s   (G2 R2 = shoot anyway)",
                f.isReady() ? "" : String.format(Locale.US, "flywheel (%.0f vs %.0f rpm) ", f.getRpm(), testRpm),
                turret.isReady() ? "" : "turret (" + turret.getStatus() + (turret.isClamped() ? ", at cable limit" : ", still settling") + ")"));
        if (haveVolley) telemetry.addLine(String.format(Locale.US,
                ">> MARK volley #%d, 1st ball first: %d of 4 done (%d in, %d short, %d long)   X in · B short · Y long · L2 clear",
                volleyNo, marksTotal(), marksIn, marksShort, marksLong));
        else telemetry.addLine("Load 4 balls and hold R2 to shoot a volley.");

        telemetry.addLine("--- Per rpm (all distances): in / short / long ---");
        for (Map.Entry<Integer, int[]> e : perRpm.entrySet()) {
            int[] r = e.getValue();
            int balls = r[0] + r[1] + r[2];
            telemetry.addLine(String.format(Locale.US, "%d rpm: %d / %d / %d   (%d volleys, %.0f%% in)",
                    e.getKey(), r[0], r[1], r[2], r[3], balls > 0 ? 100.0 * r[0] / balls : 0));
        }
        for (String s : recent) telemetry.addLine(s);
        if (fileError != null) telemetry.addLine("! Not saving to a file: " + fileError);
        if (!drive.isPoseOk()) telemetry.addLine("! Odometry problem, distance is wrong: " + drive.getStatus());
        telemetry.update();
    }

    /** Distances to test the rpm table at. */
    static final double[] TEST_SPOTS_M = {1.2, 1.6, 2.0, 2.4};

    /** e.g. "1.2 / [1.6] / 2.0 / 2.4 (move 0.05 m back)": the nearest test spot in brackets and how far to move. */
    private static String nearestSpot(double d) {
        int best = 0;
        for (int i = 1; i < TEST_SPOTS_M.length; i++)
            if (Math.abs(TEST_SPOTS_M[i] - d) < Math.abs(TEST_SPOTS_M[best] - d)) best = i;
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < TEST_SPOTS_M.length; i++) {
            if (i > 0) sb.append(" / ");
            sb.append(i == best ? String.format(Locale.US, "[%.1f]", TEST_SPOTS_M[i]) : String.format(Locale.US, "%.1f", TEST_SPOTS_M[i]));
        }
        double move = TEST_SPOTS_M[best] - d;
        sb.append(Math.abs(move) < 0.03 ? "  (on the spot)"
                : String.format(Locale.US, "  (move %.2f m %s)", Math.abs(move), move > 0 ? "back" : "closer"));
        return sb.toString();
    }

    /** Battery voltage: the one the flywheel already read this loop (switch 1), so the hub isn't asked twice. */
    private double volts() {
        double v = pollen.flywheel.getRawVolts();
        return Double.isNaN(v) ? battery.getVoltage() : v;
    }

    private void buzz() { gamepad1.rumble(200); gamepad2.rumble(200); }

    // ---------------- File ----------------
    private void openFile() {
        try {
            File dir = new File(AppUtil.FIRST_FOLDER, "rpm_tests");
            if (!dir.exists() && !dir.mkdirs()) throw new IOException("can't make " + dir);
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            String prefix = matchMode() ? "match_" : "rpm_";
            File file = new File(dir, prefix + stamp + ".csv");
            csvName = file.getPath();
            csv = new BufferedWriter(new FileWriter(file));
            traceCsv = new BufferedWriter(new FileWriter(new File(dir, prefix + stamp + "_trace.csv")), 1 << 16);
            writeTrace("volley,t_after_gate_s,target_rpm,rpm,volts,amps,loop_ms,shots_counted,state,power,boost,volts_smoothed,balls_held");
            writeSettings(new File(dir, prefix + stamp + "_settings.txt"));
            ballCsv = new BufferedWriter(new FileWriter(new File(dir, prefix + stamp + "_balls.csv")));
            writeBall("volley,ball,t_after_gate_s,distance_m,target_rpm,rpm_before,rpm_lowest,volts_before,volts_lowest,amps_peak,kicked,mark");
            write("volley,clock_time,t_s,alliance,cell,distance_m,x_in,y_in,heading_deg,target_rpm,rpm_at_gate_open,"
                    + "lowest_rpm,in,short,long,marked,shots_counted,battery_v");
        } catch (IOException e) {
            fileError = e.getMessage();
            csv = null;
            ballCsv = null;
            traceCsv = null;
        }
    }

    /** Which flywheel switches and numbers this run used, so each log can be matched to its settings later. */
    private void writeSettings(File f) {
        try (BufferedWriter w = new BufferedWriter(new FileWriter(f))) {
            w.write("MODE=" + (matchMode() ? "match test (auto-aim, rpm from distance)" : "rpm test (turret forward, fixed rpm)") + "\n");
            w.write(String.format(Locale.US,
                    "FLYWHEEL_VOLTAGE_COMP=%b%nFLYWHEEL_STRONG_KP=%b%nFLYWHEEL_FEED_BOOST=%b%nSHOTS_BY_TIME=%b%n"
                    + "KICK_AFTER_TIMED_VOLLEY=%b%nINTAKE_WHILE_SHOOTING=%b%nkF_used=%.6f%nSHOOTER_KF=%.6f%nSHOOTER_KF_12V=%.6f%nkP=%.6f%n"
                    + "FEED_BOOST_FRAC=%.3f%nVOLLEY_FEED_S=%.2f%nVOLLEY_FEED_MAX_S=%.2f%nSHOOTER_MAX_BRAKE=%.2f%n"
                    + "GATE_MOVE_S=%.2f%nbattery_at_start_v=%.2f%n"
                    + "BACKSPIN_PULLEYS=%s%nFLYWHEEL_MASS=%s%nUSE_RPM_TABLE=%b%nRPM_TABLE_M=%s%nRPM_TABLE_RPM=%s%n"
                    + "EARLY_KICK=%b%nEARLY_KICK_AFTER_FIRST_S=%.2f%nEARLY_EMPTY_AFTER_KICK_S=%.2f%nKICK_GAP_S=%.2f%n"
                    + "NO_SHOT_KICK_S=%.2f%nEMPTY_AFTER_KICK_S=%.2f%nKICK_UP_S=%.2f%nKICK_DOWN_S=%.2f%n"
                    + "fast_feed_logging=true (4th-ball sensor skipped while feeding)%n",
                    TuningValues.FLYWHEEL_VOLTAGE_COMP, TuningValues.FLYWHEEL_STRONG_KP, TuningValues.FLYWHEEL_FEED_BOOST,
                    TuningValues.SHOTS_BY_TIME, TuningValues.KICK_AFTER_TIMED_VOLLEY, TuningValues.INTAKE_WHILE_SHOOTING, pollen.flywheel.getGain(Flywheel.F),
                    TuningValues.SHOOTER_KF, TuningValues.SHOOTER_KF_12V, TuningValues.SHOOTER_KP,
                    TuningValues.FEED_BOOST_FRAC, TuningValues.VOLLEY_FEED_S, TuningValues.VOLLEY_FEED_MAX_S,
                    TuningValues.SHOOTER_MAX_BRAKE, TuningValues.GATE_MOVE_S, battery.getVoltage(),
                    TuningValues.BACKSPIN_PULLEYS, TuningValues.FLYWHEEL_MASS, TuningValues.USE_RPM_TABLE,
                    java.util.Arrays.toString(TuningValues.RPM_TABLE_M), java.util.Arrays.toString(TuningValues.RPM_TABLE_RPM),
                    TuningValues.EARLY_KICK, TuningValues.EARLY_KICK_AFTER_FIRST_S, TuningValues.EARLY_EMPTY_AFTER_KICK_S,
                    PollenSystem.KICK_GAP_S, PollenSystem.NO_SHOT_KICK_S, PollenSystem.EMPTY_AFTER_KICK_S,
                    TuningValues.KICK_UP_S, TuningValues.KICK_DOWN_S));
        } catch (IOException e) { fileError = e.getMessage(); }
    }

    /** One line, written to the file straight away, so nothing is lost if the robot is switched off. */
    private void write(String line) {
        if (csv == null) return;
        try { csv.write(line); csv.newLine(); csv.flush(); }
        catch (IOException e) { fileError = e.getMessage(); }
    }

    /** Trace lines are only flushed to the file once the gate closes, so writing doesn't slow down the volley itself. */
    private void writeTrace(String line) {
        if (traceCsv == null) return;
        try { traceCsv.write(line); traceCsv.newLine(); }
        catch (IOException e) { fileError = e.getMessage(); }
    }

    private void writeBall(String line) {
        if (ballCsv == null) return;
        try { ballCsv.write(line); ballCsv.newLine(); ballCsv.flush(); }
        catch (IOException e) { fileError = e.getMessage(); }
    }

    @Override
    public void stop() {
        LiveRpm.stop();
        if (haveVolley) saveVolley();   // also a volley nobody marked: its numbers are still useful
        pollen.stop();
        try { if (csv != null) csv.close(); if (ballCsv != null) ballCsv.close(); if (traceCsv != null) traceCsv.close(); } catch (IOException ignored) { }
    }
}
