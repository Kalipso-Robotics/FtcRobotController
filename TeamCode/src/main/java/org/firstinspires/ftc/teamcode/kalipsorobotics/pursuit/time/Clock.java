package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time;

/** Source of monotonic time. Swap in a fake in tests to control timing exactly. */
@FunctionalInterface
public interface Clock {
    long nanoTime();

    Clock SYSTEM = () -> System.nanoTime();
}
