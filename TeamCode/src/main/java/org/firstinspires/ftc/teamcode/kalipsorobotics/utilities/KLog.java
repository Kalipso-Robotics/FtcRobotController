package org.firstinspires.ftc.teamcode.kalipsorobotics.utilities;

import android.util.Log;

import java.util.function.Supplier;

public class KLog {

    /** Off for matches (zero cost). KOpMode.initializeRobot resets it to DEFAULT_DEBUG every run; a test OpMode may
     *  turn it on with setDebug(true) after that, so it never carries into the next OpMode. volatile: vision and
     *  odometry threads read it. */
    private final static boolean DEFAULT_DEBUG = true;
    private static volatile boolean DEBUG = DEFAULT_DEBUG;

    public static boolean isDebug() {
        return DEBUG;
    }

    public static void setDebug(boolean on) {
        DEBUG = on;
    }

    public static void resetDebug() {
        DEBUG = DEFAULT_DEBUG;
    }

    /**
     * Preferred overload for any log message that involves string concatenation or method calls.
     * The lambda body is never evaluated when DEBUG = false, so zero string construction
     * overhead occurs in the main loop.
     *
     * Usage: KLog.d("tag", () -> "val: " + someGetter());
     */
    public static void d(String tag, Supplier<String> message) {
        if (DEBUG) {
            Log.d("KLog_" + tag, message.get());
        }
    }

    /**
     * Use only for plain string literals where no concatenation or method calls occur.
     * Plain literals are compile-time constants and are already zero-cost.
     */
    public static void d(String tag, String message) {
        if (DEBUG) {
            Log.d("KLog_" + tag, message);
        }
    }

    public static void e(String tag, String message, Exception e) {
        if (DEBUG) {
            Log.e("KLog_" + tag, message, e);
        }
    }

    /** Lambda form of e(tag, message): the message is only built when DEBUG is on. */
    public static void e(String tag, Supplier<String> message) {
        if (DEBUG) {
            Log.e("KLog_" + tag, message.get());
        }
    }

    public static void e(String tag, String message) {
        if (DEBUG) {
            Log.e("KLog_" + tag, message);
        }
    }


}
