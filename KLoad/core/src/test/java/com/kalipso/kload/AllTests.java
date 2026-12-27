package com.kalipso.kload;

import org.junit.experimental.ParallelComputer;
import org.junit.runner.JUnitCore;
import org.junit.runner.Result;
import org.junit.runner.notification.Failure;

/** Runs every core test, several at a time. */
public final class AllTests {
    public static void main(String[] args) {
        Result r = JUnitCore.runClasses(new ParallelComputer(true, true),
                BundleTest.class, JournalTest.class, EngineTest.class, DeskTest.class, HotNamesTest.class, CrashTest.class,
                OrderTest.class, StartsTest.class);
        for (Failure f : r.getFailures()) System.out.println("FAILED " + f.getTestHeader() + ": " + f.getMessage());
        System.out.println("COUNT core tests: " + r.getRunCount() + ", failed: " + r.getFailureCount());
        System.exit(r.wasSuccessful() ? 0 : 1);
    }
}
