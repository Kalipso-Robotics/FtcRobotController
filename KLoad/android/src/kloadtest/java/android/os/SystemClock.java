package android.os;

/** Stands in for Android's class, whose clock is native code. */
public final class SystemClock {
    public static long elapsedRealtime() {
        return System.nanoTime() / 1_000_000;
    }
}
