package com.kalipso.kload;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.security.KeyPair;
import java.security.KeyPairGenerator;
import java.security.spec.ECGenParameterSpec;
import java.util.Collections;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;

/** A robot on a desk: a fake disk, a fake SDK, and the real engine. Checks the rules on every load. */
final class Rig implements Host {
    static final String LIBS = Bytes.sha256("libs".getBytes(Bytes.UTF8));
    static final String APP = Bytes.sha256("app".getBytes(Bytes.UTF8));
    static final KeyPair KEY = newKey();
    static final KeyPair STRANGER = newKey();

    private static final Map<String, byte[]> SIGNED = new ConcurrentHashMap<String, byte[]>();
    static final int GOOD = 0, THROWS = 1, KILLS_APP = 2;

    final SimFs fs;
    final Keys keys;
    String app = APP;
    Engine engine;
    boolean opModeActive = false;
    /** The OpMode ignores STOP, and the SDK does nothing about it. */
    boolean stubborn = false;
    /** The OpMode ignores STOP, and the SDK ends the app for it. */
    boolean stuck = false;
    /** The driver presses INIT as soon as the OpMode has stopped. */
    boolean quickDriver = false;
    int stops = 0;

    /** The app ended here. */
    static final class Ended extends Error {
        private static final long serialVersionUID = 1L;
    }

    /** What each bundle does when it loads. */
    final Map<String, Integer> behaviour = new HashMap<String, Integer>();
    final Set<String> signedByUs = new HashSet<String>();
    final Map<String, Integer> loads = new HashMap<String, Integer>();
    final Set<String> everGood = new HashSet<String>();
    /** The newest build that was started since the last full install. Nothing older may ever run after it. */
    long newestStarted = 0;
    String loaded = "nothing";
    /** The robot can't write the copy that it would run. */
    boolean cannotWriteCopy = false;
    /** The engine asked for an app restart. What it does after that must not matter, so it comes a little later. */
    volatile boolean restartDue = false;
    int tells = 0;
    /** Warnings that hot code is running, counted apart from the warnings that something went wrong. */
    int hotTells = 0;

    Rig() {
        this(new SimFs());
    }

    Rig(SimFs fs) {
        this.fs = fs;
        try {
            keys = Keys.parse(Keys.line("laptop", KEY.getPublic()));
        } catch (Exception e) {
            throw new AssertionError(e);
        }
    }

    static KeyPair newKey() {
        try {
            KeyPairGenerator g = KeyPairGenerator.getInstance("EC");
            g.initialize(new ECGenParameterSpec("secp256r1"));
            return g.generateKeyPair();
        } catch (Exception e) {
            throw new AssertionError(e);
        }
    }

    byte[] bundle(long build, int behaves) {
        return bundle(build, behaves, LIBS, KEY);
    }

    byte[] bundle(long build, int behaves, String libs, KeyPair key) {
        try {
            // Signing is slow and the crash tests need the same few bundles thousands of times.
            String same = build + " " + libs + " " + (key == KEY);
            byte[] raw = SIGNED.get(same);
            if (raw == null) {
                raw = Bundle.sign(build, libs, "test " + build,
                        Collections.singletonMap("code.jar", ("code " + build).getBytes(Bytes.UTF8)), key.getPrivate());
                SIGNED.put(same, raw);
            }
            behaviour.put(Bundle.idOf(raw), behaves);
            if (key == KEY && libs.equals(LIBS)) signedByUs.add(Bundle.idOf(raw));
            return raw;
        } catch (Exception e) {
            throw new AssertionError(e);
        }
    }

    /** A normal install. The app starts at the next boot. */
    void install(String name) {
        app = Bytes.sha256(name.getBytes(Bytes.UTF8));
        newestStarted = 0;
        everGood.clear();
    }

    Rig boot() {
        opModeActive = false;
        loaded = "nothing";
        restartDue = false;
        engine = new Engine(fs, keys, app, LIBS, this);
        engine.boot();
        assertEquals("the engine and the robot agree", engine.running(), loaded);
        return this;
    }

    /** No team code may run only because of a bundle that was never confirmed. Not for a disk that fails right now. */
    void checkConfirmedCodeStays(String where) {
        if (loaded.equals("none")) assertFalse(where + ": confirmed code was stopped", everGood.contains(engine.failed()));
    }

    void confirm() {
        String id = engine.running();
        engine.confirm(id);
        if (!id.equals("base") && engine.phase(id)[0].equals("confirmed")) everGood.add(id);
    }

    /** Deploys and lets it run its health window. */
    String deploy(long build, int behaves) throws Refused {
        String id = engine.accept(bundle(build, behaves));
        tick();
        confirm();
        return id;
    }

    /** One look by the engine, and the app restart it asks for. */
    boolean tick() {
        boolean asked = engine.tick();
        if (restartDue) boot();
        return asked;
    }

    void refused(byte[] raw, String why) {
        try {
            engine.accept(raw);
            fail("should have been refused: " + why);
        } catch (Refused e) {
            assertTrue(e.getMessage() + " should mention " + why, e.getMessage().contains(why));
        }
    }

    @Override
    public void load(Bundle b) throws StorageFailed {
        if (fs.dead) throw new SimFs.PowerCut();
        if (cannotWriteCopy) throw new StorageFailed(new java.io.IOException("full (test)"));
        assertFalse("code changed while an OpMode was running", opModeActive);
        assertTrue("ran a bundle we never signed", signedByUs.contains(b.id));
        assertEquals("code " + b.build, new String(b.files().get("code.jar"), Bytes.UTF8));
        assertTrue("older code took the place of newer code", b.build >= newestStarted);
        newestStarted = b.build;
        Integer n = loads.get(b.id);
        loads.put(b.id, n == null ? 1 : n + 1);
        int behaves = behaviour.get(b.id);
        if (behaves == THROWS) throw new NoClassDefFoundError("team code is broken (test)");
        if (behaves == KILLS_APP) {
            fs.dead = true;
            throw new SimFs.PowerCut();
        }
        loaded = b.id;
    }

    @Override
    public void loadBase() {
        assertFalse(opModeActive);
        assertEquals("the installed app's code took the place of newer code", 0, newestStarted);
        loaded = "base";
    }

    @Override
    public void loadNothing(String why) {
        assertFalse(opModeActive);
        assertFalse("nobody can tell why", why.isEmpty());
        loaded = "none";
    }

    @Override
    public byte[] installedSources() {
        return "installed\nend\n".getBytes(Bytes.UTF8);
    }

    @Override
    public void restart() {
        assertFalse("the app restarted while an OpMode was running", opModeActive);
        restartDue = true;
    }

    @Override
    public String opMode() {
        return opModeActive ? "TeleOp Blue" : null;
    }

    @Override
    public boolean stopOpMode() {
        stops++;
        if (stuck) throw new Ended();
        if (stubborn) return false;
        opModeActive = quickDriver;
        return true;
    }

    @Override
    public boolean whenIdle(Runnable action) {
        if (opModeActive) return false;
        action.run();
        return true;
    }

    @Override
    public void tell(String message) {
        if (message.startsWith(Engine.HOT)) hotTells++;
        else tells++;
    }

    @Override
    public void note(String message) {
        // A log that is broken must change nothing, so in every test it is.
        throw new IllegalStateException("the log is broken (test)");
    }
}
