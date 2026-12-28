package com.kalipso.kload;

import java.io.IOException;
import java.util.HashSet;
import java.util.Set;

/**
 * Decides which code runs. The rules, each checked by a test and by the model in formal/:
 *
 * 1. Bytes run only after their signature, hashes and libraries were checked in private storage.
 * 2. The state file is replaced whole, and only after the bundle it names is durable.
 * 3. Code changes only when the app starts. To start new code the engine restarts the app, and only
 *    while no OpMode is active. A new bundle has the active one stopped first, or is given up. So no thread, static value or class of the old code is left, as
 *    after a normal install.
 * 4. A new bundle is on trial until {@link #confirm}. If it can't load, or starts too often without
 *    that, no team code runs at all until the next push or full install. Older code never takes its
 *    place, because then nobody could trust that what runs is what was sent.
 * 5. An older build number is never accepted again.
 */
public final class Engine {
    static final String STATE = "state";
    static final String STATE_NEW = "state.new";
    static final String STAGING = "staging";
    static final String BUNDLES = "bundles";
    /** How the warning about hot code begins. */
    static final String HOT = "K Load started hot loaded code";
    /** How the reason begins if a bundle was fine but never started, so the code from before it still runs. */
    public static final String GAVE_UP = "gave up on this push. ";
    private static final String STARTED = "an OpMode was started at the same moment. Push again";
    /** The file in a bundle that lists the source files it was built from. */
    public static final String SOURCES = "sources.txt";

    /** Starts a bundle on trial gets. Two, so one flat battery during a trial does not cost you the deploy. */
    static final int TRIAL_STARTS = 2;

    private final Fs fs;
    private final Keys keys;
    private final String app;
    private final String libs;
    private final Host host;
    private volatile State state;
    private volatile String running = State.BASE;
    /** Set when storage fails half way. No more deploys until the app restarts and reads the disk again. */
    private String broken;
    /** The bundle we restarted the app for. If we are still here, that failed, and trying again would only repeat it. */
    private String restartedFor = "";
    /** True if this app start was the first one of the running bundle. */
    private boolean firstStart = false;
    private byte[] sources;

    /**
     * @param app  SHA-256 of the installed app file
     * @param libs fingerprint of the libraries inside it, written by the build
     */
    public Engine(Fs fs, Keys keys, String app, String libs, Host host) {
        this.fs = fs;
        this.keys = keys;
        this.app = app;
        this.libs = libs;
        this.host = host;
    }

    /** Call once per app start, before any OpMode can run. Never throws: the worst case is no team code. */
    public synchronized void boot() {
        try {
            fs.mkdirs(STAGING);
            fs.mkdirs(BUNDLES);
            fs.syncDir("");
            for (String f : fs.list(STAGING)) fs.delete(STAGING + "/" + f);
        } catch (IOException e) {
            broken = "storage: " + e.getMessage();
        }
        state = readState();
        State next = state.copy();
        String promoted = null;
        if (!app.equals(next.app)) {
            next = new State();
            next.app = app;
            next.highest = state.highest;
            note("new full install, so older bundles are dropped");
        } else if (!State.NONE.equals(next.pending)) {
            promote(next);
            promoted = next.current;
        } else if (!next.good) {
            if (next.tries >= TRIAL_STARTS) stop(next, "it did not stay up after " + next.tries + " starts");
            else next.tries++;
        }
        if (!save(next)) {
            // The start could not be counted. Only code that was already good may run uncounted.
            state = next;
            if (!next.good) stop(state, "storage failed during its trial. After a restart it may run");
        }
        note("start: current " + brief(state.current) + (state.good ? " (confirmed)" : " (trial)") + ", unconfirmed starts "
                + state.tries + ", highest build " + state.highest);
        collect();
        launch();
        firstStart = running.equals(promoted);
    }

    /**
     * A warning on the Driver Station that hot code was started, or that none could be. Also call it at
     * every robot restart. It says what happened, not what runs now, because a warning can't be taken back.
     */
    public synchronized void sayIfHot() {
        if (State.NONE.equals(state.current)) tell("PUSH FAILED. No team code runs. Push again or do a normal install. " + state.failedWhy);
        else if (!State.BASE.equals(running)) tell(HOT + " in place of the installed app's. A normal install replaces it.");
    }

    /**
     * Checks a bundle and keeps it for the next idle moment. Safe to call again with the same bytes.
     * Returns the id.
     */
    public String accept(byte[] raw) throws Refused {
        return accept(raw, null);
    }

    /** The same, but only if the bundle has this id. */
    synchronized String accept(byte[] raw, String expected) throws Refused {
        Bundle b = Bundle.open(raw, keys);
        if (expected != null && !b.id.equals(expected)) throw new Refused("the file name does not match the bundle");
        if (b.id.equals(state.pending) || b.id.equals(state.current)) return b.id;
        if (broken != null) throw new Refused("restart the robot first. " + broken);
        if (!b.libs.equals(libs)) {
            throw new Refused("the libraries changed since the last full install. Do a normal install");
        }
        if (b.build <= state.highest) {
            throw new Refused("build " + b.build + " is not newer than " + state.highest + ". Deploy again");
        }
        note("checked " + brief(b.id) + ": signature, file hashes, libraries and build number " + b.build + " are fine, " + raw.length + " bytes");
        String staged = STAGING + "/" + b.id;
        String kept = BUNDLES + "/" + b.id;
        try {
            fs.write(staged, raw);
            fs.sync(staged);
            fs.rename(staged, kept);
            fs.syncDir(BUNDLES);
        } catch (IOException e) {
            quietDelete(staged);
            quietDelete(kept);
            throw new Refused("the robot could not store the bundle: " + e.getMessage());
        }
        State next = state.copy();
        next.pending = b.id;
        next.highest = b.build;
        if (!save(next)) throw new Refused("the robot could not store its state. After a restart it may run the old code or this one. " + broken);
        collect();
        note("stored " + brief(b.id));
        return b.id;
    }

    /**
     * Restarts the app if a bundle is pending. {@link #boot} then starts it. The bundle is already
     * durable, so it does not matter how the app ends. If an OpMode was started just now, the bundle is
     * dropped: waiting for it would restart the robot at a moment nobody chose, such as between
     * autonomous and driving.
     */
    public synchronized boolean tick() {
        if (!due()) return false;
        boolean asked = host.whenIdle(new Runnable() {
            @Override
            public void run() {
                restartedFor = state.pending;
                note("restarting the app to start " + brief(state.pending));
                try {
                    host.restart();
                } catch (RuntimeException e) {
                    tell("K Load could not restart the app. Restart the robot to start the new code. " + e);
                }
            }
        });
        if (!asked) drop();
        return asked;
    }

    /** True if {@link #tick} has a bundle to restart the app for. */
    synchronized boolean due() {
        return !State.NONE.equals(state.pending) && broken == null && !state.pending.equals(restartedFor);
    }

    /** The OpMode that is in the way, or null. */
    String opMode() {
        return host.opMode();
    }

    /**
     * Stops this OpMode for the bundle that waits, or gives the bundle up. It is stored by now, so if the SDK
     * has to restart the app to end the OpMode, that start is the one that runs it. Not synchronized, because
     * a crash in the meantime must not wait for it.
     */
    void stop(String opMode) {
        note("stopping \"" + opMode + "\" to start new code");
        long start = System.nanoTime();
        if (host.stopOpMode()) {
            note("stopped \"" + opMode + "\" after " + (System.nanoTime() - start) / 1000000 + " ms");
            return;
        }
        String now = host.opMode();
        drop(now == null || now.equals(opMode) ? "\"" + opMode + "\" did not stop in time. Stop it and push again" : STARTED);
        tell("K Load refused the last push, so the code from before it still runs. " + failedWhy());
    }

    /** Gives up a bundle that did not start yet, because an OpMode is active. */
    public void drop() {
        drop(STARTED);
    }

    private synchronized void drop(String why) {
        if (State.NONE.equals(state.pending)) return;
        State next = state.copy();
        next.failed = next.pending;
        next.failedWhy = Bytes.oneLine(GAVE_UP + why);
        next.pending = State.NONE;
        if (save(next)) note("dropped " + brief(next.failed) + ": " + next.failedWhy);
    }

    /** True while the running code has not proven itself. Never waits, so that a crash can ask first of all. */
    public boolean onTrial() {
        State s = state;
        return !s.good && running.equals(s.current);
    }

    /**
     * The app crashed. During a trial that is a failure at once. Android 7 can keep a crashed app's process
     * for minutes, with its threads and its OpMode, so without this it would pass its health window. Returns
     * true if the app must be ended now. The next start then runs no team code.
     */
    public synchronized boolean crashed(String why) {
        note("the app crashed: " + why);
        if (state.good || !running.equals(state.current)) return false;
        State next = state.copy();
        stop(next, "the app crashed: " + why);
        if (!save(next)) state = next;
        return true;
    }

    /** The adapter saw {@code id} stay healthy for its whole window. */
    public synchronized void confirm(String id) {
        if (State.BASE.equals(id) || !id.equals(running) || !id.equals(state.current)) return;
        if (state.good) return;
        State next = state.copy();
        next.good = true;
        next.tries = 0;
        if (save(next)) note("confirmed " + brief(id));
    }

    /** The code that is loaded now: a bundle id, "base" for the installed app's, or "none" after a failure. */
    public synchronized String running() {
        return running;
    }

    /** True if new code started for the first time at this app start. */
    public synchronized boolean firstStart() {
        return firstStart;
    }

    /** The source files of the running code, or null if nobody wrote them down. */
    synchronized byte[] sources() {
        return sources;
    }

    /** The bundle that starts next, or "none". */
    synchronized String pending() {
        return state.pending;
    }

    /** The last bundle that did not make it, or "none". */
    synchronized String failed() {
        return state.failed;
    }

    /** Why it did not, or why no team code runs. */
    synchronized String failedWhy() {
        return state.failedWhy;
    }

    public synchronized long highest() {
        return state.highest;
    }

    public String libs() {
        return libs;
    }

    /** Which full install this is. A laptop names it with every bundle. */
    public String app() {
        return app;
    }

    /** What happened to a bundle, as a phase and an optional reason. */
    public synchronized String[] phase(String id) {
        if (id.equals(state.pending)) {
            if (broken == null) return new String[]{"waiting", "the app restarts to start it. If it does not, restart the robot"};
            return new String[]{"failed", "the robot could not write to storage, so it has not started. Restart the robot. After a restart it may run. " + broken};
        }
        if (id.equals(state.current)) {
            if (!id.equals(running)) return new String[]{"failed", "it is not the code that is running"};
            return new String[]{state.good ? "confirmed" : "trial", ""};
        }
        if (id.equals(state.failed)) return new String[]{"failed", state.failedWhy
                + (State.NONE.equals(state.current) ? ". No team code runs now" : "")};
        return new String[]{"replaced", "a newer deploy took its place"};
    }

    /** Ids worth answering for after a restart. */
    synchronized Set<String> known() {
        Set<String> out = new HashSet<String>();
        for (String id : new String[]{state.pending, state.current, state.failed}) {
            if (Bytes.isSha256(id)) out.add(id);
        }
        return out;
    }

    private static void promote(State s) {
        s.current = s.pending;
        s.pending = State.NONE;
        s.good = false;
        s.tries = 1;
    }

    /** From now on no team code runs. */
    private static void stop(State s, String why) {
        s.failed = s.current;
        s.failedWhy = Bytes.oneLine(why);
        s.current = State.NONE;
        s.good = true;
        s.tries = 0;
    }

    /** Runs state.current, or no team code if that fails. */
    private void launch() {
        if (State.BASE.equals(state.current)) {
            host.loadBase();
            running = State.BASE;
            sources = host.installedSources();
            note("running the installed app");
            return;
        }
        if (!State.NONE.equals(state.current)) {
            State next = state.copy();
            try {
                byte[] raw;
                try {
                    raw = fs.read(BUNDLES + "/" + state.current, Bundle.MAX_SIZE);
                } catch (IOException e) {
                    // Maybe only this time. So the saved state and the file stay, and the next start tries again.
                    broken = "storage: " + e.getMessage();
                    throw new Refused("the robot could not read it. Restart the robot. " + e.getMessage());
                }
                Bundle b = Bundle.open(raw, keys);
                if (!b.id.equals(state.current)) throw new Refused("the stored bundle is not the one we saved");
                if (!b.libs.equals(libs)) throw new Refused("it was built for other libraries");
                long start = System.nanoTime();
                try {
                    host.load(b);
                } catch (Host.StorageFailed e) {
                    // As above: a full disk must not cost the team its good code for good.
                    broken = "storage: " + e.getMessage();
                    throw new Refused("the robot could not write it. Restart the robot. " + e.getMessage());
                }
                running = b.id;
                sources = b.files().get(SOURCES);
                note("running " + brief(b.id) + ", loaded in " + (System.nanoTime() - start) / 1000000 + " ms");
                sayIfHot();
                return;
            } catch (Throwable t) {
                // Team code can throw anything while it loads, errors included.
                stop(next, t instanceof Refused ? t.getMessage() : t.toString());
            }
            if (!save(next)) state = next;
        }
        host.loadNothing(state.failedWhy);
        running = State.NONE;
        sources = null;
        note("running no team code");
        sayIfHot();
    }

    /** Neither of these may get in the way of starting the robot. */
    void tell(String message) {
        try {
            host.tell(message);
        } catch (RuntimeException e) {
            // Nobody heard it.
        }
        note(message);
    }

    void note(String message) {
        try {
            host.note(message);
        } catch (RuntimeException e) {
            // Not logged.
        }
    }

    static String brief(String id) {
        return id.length() > 12 ? id.substring(0, 12) : id;
    }

    private boolean save(State next) {
        // After a half-finished write the disk may be ahead of us. Never write over it.
        if (broken != null) return false;
        try {
            fs.write(STATE_NEW, next.encode());
            fs.sync(STATE_NEW);
            fs.rename(STATE_NEW, STATE);
            fs.syncDir("");
            state = next;
            return true;
        } catch (IOException e) {
            broken = "storage: " + e.getMessage();
            tell("K Load cannot write to storage. Deploys are off until the robot restarts. " + e.getMessage());
            return false;
        }
    }

    private State readState() {
        State s = new State();
        s.app = app;
        try {
            if (!fs.exists(STATE)) return s;
            s.current = State.NONE;
            State saved = State.decode(fs.read(STATE, 64 * 1024));
            if (saved != null) return saved;
        } catch (IOException e) {
            s.current = State.NONE;
            broken = "storage: " + e.getMessage();
            s.failedWhy = "the robot could not read its storage. Restart the robot. " + e.getMessage();
            return s;
        }
        // Never seen in the crash tests. Storage itself went bad, and nobody knows any more which code was sent last.
        s.failedWhy = "K Load's saved state was damaged";
        try {
            for (String f : fs.list(BUNDLES)) {
                try {
                    s.highest = Math.max(s.highest, Bundle.open(fs.read(BUNDLES + "/" + f, Bundle.MAX_SIZE), keys).build);
                } catch (Refused skip) {
                    // Not ours, so it says nothing about our build numbers.
                }
            }
        } catch (IOException e) {
            broken = "storage: " + e.getMessage();
        }
        return s;
    }

    /** Deletes bundles nothing points to. Only called after the state is durable. */
    private void collect() {
        if (broken != null) return;
        try {
            for (String f : fs.list(BUNDLES)) {
                if (!f.equals(state.current) && !f.equals(state.pending)) {
                    fs.delete(BUNDLES + "/" + f);
                }
            }
        } catch (IOException e) {
            // Only costs space. The next collect tries again.
        }
    }

    private void quietDelete(String path) {
        try {
            fs.delete(path);
        } catch (IOException e) {
            // Staging is emptied at the next start.
        }
    }
}
