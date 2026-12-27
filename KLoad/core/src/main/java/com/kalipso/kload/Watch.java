package com.kalipso.kload;

/**
 * What the robot does a few times a second. Trouble with the shared folder only stops deploys: code
 * that is already on the robot still gets confirmed, so a full disk can't cost you a good build.
 */
public final class Watch {
    private final Engine engine;
    private final Desk desk;
    private final long healthyMs;
    private String last;
    private long since;
    private boolean fresh = false;

    /** @param healthyMs how long new code must keep the app alive before it counts as good */
    public Watch(Engine engine, Desk desk, long healthyMs) {
        this.engine = engine;
        this.desk = desk;
        this.healthyMs = healthyMs;
    }

    /** Returns what went wrong with the shared folder, or null. */
    public String step(boolean opModeActive, long nowMs) {
        if (fresh) {
            // The window starts here. Checking and loading the code took time and proves nothing.
            since = nowMs;
            fresh = false;
        }
        String trouble = null;
        // Before the shared folder, because trouble there must not leave code waiting that starts after this OpMode.
        if (opModeActive) engine.drop();
        try {
            desk.poll(opModeActive);
        } catch (Exception e) {
            trouble = "deploys are off, because the shared folder failed: " + e.getMessage();
        }
        String now = engine.running();
        if (!now.equals(last)) {
            last = now;
            fresh = true;
        } else if (nowMs - since >= healthyMs) {
            engine.confirm(now);
        }
        return trouble;
    }
}
