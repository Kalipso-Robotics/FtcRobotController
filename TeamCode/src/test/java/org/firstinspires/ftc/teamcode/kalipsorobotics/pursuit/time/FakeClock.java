package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time;

public class FakeClock implements Clock {
    private long nanos;

    @Override
    public long nanoTime() {
        return nanos;
    }

    public void advanceMillis(double millis) {
        nanos += (long) (millis * 1e6);
    }
}
