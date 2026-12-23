package org.firstinspires.ftc.teamcode;

import android.content.Context;

import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;

import java.util.Locale;

import fi.iki.elonen.NanoHTTPD;

/**
 * Lets the shot tracker on a laptop read the flywheel rpm over the robot's Wi-Fi. For TESTING only:
 * rule R704 forbids a laptop on the robot's Wi-Fi during a match, so this is off unless a test OpMode
 * turns it on.
 *
 * The control loop only writes numbers it already has into memory. The laptop asks for them, and the
 * SDK's own web server answers on its own thread. A slow or missing laptop can't slow the robot down.
 *
 * Used by New Bot RPM Test and New Bot Match Test (NewBotRpmTest.java). Never use it in New Bot itself.
 */
public class LiveRpm {
    private static final int KEEP = 20000;                 // about 10 minutes at 33 loops per second
    private static final int MAX_LINES = 2000;             // per answer
    private static final String BOOT = Long.toHexString(System.currentTimeMillis());

    private static final class Data {
        final long[] ms = new long[KEEP];
        final float[] target = new float[KEEP], rpm = new float[KEEP], volts = new float[KEEP];
        final int[] shots = new int[KEEP];
        final boolean[] gate = new boolean[KEEP];
        final Object[] state = new Object[KEEP];
    }

    private static volatile Data data;                     // memory is only used once a test starts
    private static volatile long count;                    // written last, so the reader never sees half a row
    private static volatile boolean on;

    public static void start() {
        if (data == null) data = new Data();
        on = true;
    }

    public static void stop() {
        on = false;                                        // rows stay readable until the next start of the robot app
    }

    /** gateOpen: true from the moment the gate opens until the volley is over (pollen.isVolley()). */
    public static void add(boolean gateOpen, double targetRpm, double rpm, double volts, int shots, Object state) {
        Data d = data;
        if (!on || d == null) return;
        int i = (int) (count % KEEP);
        d.ms[i] = System.nanoTime() / 1000000L;
        d.gate[i] = gateOpen;
        d.target[i] = (float) targetRpm;
        d.rpm[i] = (float) rpm;
        d.volts[i] = Double.isNaN(volts) ? 0 : (float) volts;
        d.shots[i] = shots;
        d.state[i] = state;
        count = count + 1;
    }

    static String answer(long after) {
        Data d = data;
        long n = count;
        StringBuilder s = new StringBuilder(4096);
        s.append("#live-rpm 1,").append(BOOT).append(',').append(System.nanoTime() / 1000000L).append(',').append(n);
        if (d == null) return s.toString();
        long first = Math.max(after, n - KEEP + 200);      // keep clear of the rows being overwritten
        long last = Math.min(n, first + MAX_LINES);
        for (long k = Math.max(0, first); k < last; k++) {
            int i = (int) (k % KEEP);
            s.append('\n').append(k + 1).append(',').append(d.ms[i]).append(',').append(d.gate[i] ? 1 : 0).append(',')
                    .append(Math.round(d.target[i])).append(',').append(Math.round(d.rpm[i])).append(',')
                    .append(String.format(Locale.US, "%.2f", d.volts[i])).append(',').append(d.shots[i]).append(',').append(d.state[i]);
        }
        return s.toString();
    }

    @WebHandlerRegistrar
    public static void register(Context context, WebHandlerManager manager) {
        manager.register("/live-rpm", session -> {
            long after = 0;
            try {
                String a = session.getParms().get("after");
                if (a != null) after = Math.max(0, Long.parseLong(a));
            } catch (NumberFormatException ignored) { }
            return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK, "text/plain", answer(after));
        });
    }
}
