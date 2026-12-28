package com.kalipso.kload;

import java.io.IOException;

/** What the engine needs from the robot. The Android version is in android/, the test one in core tests. */
public interface Host {
    /** The robot could not write what it needs to start the code. That says nothing about the code. */
    final class StorageFailed extends IOException {
        private static final long serialVersionUID = 1L;

        public StorageFailed(IOException e) {
            super(e.getMessage(), e);
        }
    }

    /**
     * Makes this bundle the running code. Only called while the app starts, before any team code ran.
     * Either all of it takes effect or it throws, and then no team code runs.
     */
    void load(Bundle bundle) throws Exception;

    /** Uses the code inside the installed app. Must not throw. */
    void loadBase();

    /** Runs no team code, neither hot nor installed, and shows this reason to the driver. Must not throw. */
    void loadNothing(String why);

    /** The list of source files the installed app was built from. Null if it has none. Must not throw. */
    byte[] installedSources();

    /**
     * Ends the app's process and starts the app again, so that nothing of the old code is left. On a
     * robot this does not return. It throws if the app can't be restarted.
     */
    void restart();

    /** The OpMode that runs or was asked to start. Null if there is none. */
    String opMode();

    /**
     * Stops the active OpMode the way the Driver Station's STOP does, which also turns the motors off, and
     * waits a few seconds for its end. False if it goes on. The SDK restarts the app when an OpMode ignores
     * STOP, so this may never return.
     */
    boolean stopOpMode();

    /**
     * Runs the action while no OpMode is active, and keeps any OpMode from starting until it ends.
     * Returns false, without running it, if an OpMode is active.
     */
    boolean whenIdle(Runnable action);

    /** Something a person should see. */
    void tell(String message);

    /** Something for the log. The engine never depends on it. */
    void note(String message);
}
