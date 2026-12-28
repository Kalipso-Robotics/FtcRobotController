package com.kalipso.kload.cli;

import static org.junit.Assert.*;

import com.kalipso.kload.*;
import java.io.IOException;
import java.lang.reflect.*;
import java.nio.file.*;
import java.security.PrivateKey;
import java.util.*;
import java.util.concurrent.*;
import java.util.concurrent.atomic.*;
import org.junit.*;
import org.junit.rules.TemporaryFolder;

/** Breaks storage and the link while the real Deploy talks to the real engine, then checks each sentence it says. */
public class ClaimTest {
    static final String LIBS = Bytes.sha256("libs".getBytes(Bytes.UTF8)), APP = Bytes.sha256(new byte[1]);
    @Rule public final TemporaryFolder tmp = new TemporaryFolder();
    PrivateKey key; Keys keys;

    @Before public void k() throws Exception {
        Path f = tmp.getRoot().toPath().resolve("h/k"); keys = Keys.parse(KeyFile.create(f, "t")); key = KeyFile.read(f);
    }

    static final Set<String> WRITES = new HashSet<>(Arrays.asList("write", "sync", "rename", "delete", "syncDir", "mkdirs"));

    /** A real folder where changing operation number `at` fails, once or from there on. Off while armed is false. */
    static final class Failing implements InvocationHandler {
        final Fs in; int at = -1; boolean forever; int n = 0; volatile boolean armed;
        Failing(Fs in) { this.in = in; }
        public Object invoke(Object p, Method m, Object[] a) throws Throwable {
            if (armed && WRITES.contains(m.getName())) {
                int k = n++;
                if (at >= 0 && (k == at || forever && k > at)) throw new IOException("I/O error (test)");
            }
            try { return m.invoke(in, a); } catch (InvocationTargetException e) { throw e.getCause(); }
        }
        Fs fs() { return (Fs) Proxy.newProxyInstance(Fs.class.getClassLoader(), new Class<?>[]{Fs.class}, this); }
    }

    final class Robot implements Host {
        final Path root; Failing priv, shared; volatile String loaded = "nothing"; volatile boolean opMode, stubborn, stuck; /* stuck: Android does not restart the app */ Engine engine; Thread t; volatile boolean stop; Watch w;
        volatile String libs = LIBS, app = APP;
        Robot(Path root) { this.root = root; }
        void start() throws IOException {
            stop = false;
            priv = new Failing(new DiskFs(root.resolve("private"))); shared = new Failing(new DiskFs(root.resolve("shared")));
            app();
            t = new Thread(() -> { try { while (!stop) { look(); Thread.sleep(20); } } catch (InterruptedException e) { } });
            t.setDaemon(true); t.start();
        }
        /** A new life of the app. Storage that fails goes on failing. */
        void app() {
            engine = new Engine(priv.fs(), keys, app, libs, this); engine.boot();
            w = new Watch(engine, new Desk(shared.fs(), engine), 200);
            look();
        }
        void look() { try { w.step(opMode, System.nanoTime() / 1000000); } catch (FakeRobot.Restart e) { app(); } }
        void close() throws Exception { stop = true; t.join(); }
        public void restart() { if (!stuck) throw new FakeRobot.Restart(); }
        public byte[] installedSources() { return null; }
        public void load(Bundle b) { loaded = b.id; }
        public void loadBase() { loaded = "base"; }
        public void loadNothing(String why) { loaded = "none"; }
        public String opMode() { return opMode ? "TeleOp Blue" : null; }
        public boolean stopOpMode() { if (!stubborn) opMode = false; return !stubborn; }
        public boolean whenIdle(Runnable r) { if (opMode) return false; r.run(); return true; }
        public void tell(String m) { }
        public void note(String m) { }
    }

    String adb(Robot r, String extra) throws Exception {
        String sh = Script.write(r.root.resolve("adb" + System.nanoTime()),
                "export FAKE_ROOT='" + Script.path(r.root.resolve("shared")) + "' FAKE_MODE=ok\n" + extra + "\nexec " + Script.ADB + " \"$@\"");
        // Linux refuses a script that another starting process still holds open. Not about K Load, so wait it out.
        for (int tries = 0; ; tries++) try { new ProcessBuilder(sh, "warmup").start().waitFor(); break; }
        catch (IOException busy) { if (tries == 500) throw busy; Thread.sleep(20); }
        Files.deleteIfExists(r.root.resolve("calls")); return sh;
    }

    /** Null if what was said is true, otherwise the lie. */
    String check(Robot r, String adb, int seconds, boolean confirm) throws Exception {
        Deploy d = new Deploy(new Adb(adb, null), x -> { }); d.answerSeconds = seconds; d.pushSeconds = 2; d.confirm = confirm;
        String said;
        try { String id = d.run(LIBS, "", () -> Collections.singletonMap("code.jar", new byte[500]), key);
            kinds.add("ok"); return id.equals(r.loaded) ? null : "said running, but " + r.loaded; } catch (Deploy.Stop e) { said = e.getMessage(); }
        kinds.add(said.replaceAll("[0-9]+", "").substring(0, Math.min(60, said.length())));
        boolean now = runs(r);
        if (said.contains("still waiting")) {
            if (now) return "it runs already: " + said;
            r.opMode = false;
            // The sentence gives no time, and a busy Windows machine needs more than a second to check and load it.
            for (long end = System.nanoTime() + 15_000_000_000L; r.loaded.equals("base") && System.nanoTime() < end; ) Thread.sleep(20);
            return r.loaded.equals("base") ? "NO OPMODE RUNS AND IT NEVER STARTED, the robot says [" + answers(r.root.resolve("shared")) + "]: " + said : null;
        }
        if (said.contains("can't tell") || said.contains("After a restart it may run")) return null;
        if (said.contains("Your new code started")) return now ? null : said;
        if (said.contains("not running")) return now ? "it does run: " + said : null;
        r.opMode = false; Thread.sleep(700);
        if (runs(r)) return "it runs: " + said;
        r.close(); r.start(); Thread.sleep(200);
        return runs(r) ? "it runs after a restart: " + said : null;
    }
    /** Pushed code, and not the installed app's or none. */
    static boolean runs(Robot r) { return r.loaded.length() == 64; }
    /** What the robot last wrote for the laptop, so a failure says why. */
    static String answers(Path shared) throws IOException {
        StringBuilder b = new StringBuilder();
        try (java.util.stream.Stream<Path> s = Files.list(shared.resolve("answers"))) { for (Path p : (Iterable<Path>) s::iterator) b.append(new String(Files.readAllBytes(p), "UTF-8").replace('\n', ' ')); }
        return b.toString();
    }
    final Set<String> kinds = Collections.synchronizedSet(new TreeSet<>());

    void all(List<Callable<String>> jobs, String what) throws Exception {
        ExecutorService pool = Executors.newFixedThreadPool(8); Map<String, Integer> bad = new TreeMap<>(); int n = 0;
        for (Future<String> f : pool.invokeAll(jobs)) if (f.get() != null) { n++; String k = f.get().replaceFirst("^\\[.*?\\] ", ""); bad.merge(k, 1, Integer::sum); if (bad.get(k) == 1) System.out.println("  e.g. " + f.get()); }
        pool.shutdown();
        System.out.println("COUNT " + what + ": " + jobs.size() + " runs, false: " + n + "\n  answers: " + kinds);
        assertTrue(n + " false answers " + bad, bad.isEmpty());
    }

    @Test public void privateStorageFailsDuringADeploy() throws Exception { storage(true); }
    @Test public void sharedStorageFailsDuringADeploy() throws Exception { storage(false); }

    void storage(boolean priv) throws Exception {
        List<Callable<String>> jobs = new ArrayList<>();
        for (int at = 0; at < 22; at++) for (boolean forever : new boolean[]{false, true}) for (int op = 0; op < 3; op++) {
            final int a = at, o = op; final boolean fe = forever;
            jobs.add(() -> {
                Robot r = new Robot(tmpDir()); r.start(); r.opMode = o > 0; r.stubborn = o == 2;
                Failing f = priv ? r.priv : r.shared; f.at = a; f.forever = fe; f.armed = true;
                String lie = check(r, adb(r, ""), 2, o != 1); r.close();
                return lie == null ? null : "[op " + a + " forever " + fe + " opmode " + o + "] " + lie;
            });
        }
        all(jobs, (priv ? "private" : "shared") + " storage errors");
    }
    synchronized Path tmpDir() throws IOException { return tmp.newFolder().toPath(); }

    /** The link fails for a while and comes back, or a command arrives late, after adb gave up on it. */
    @Test public void linkGapsAndLateCommands() throws Exception {
        List<Callable<String>> jobs = new ArrayList<>();
        for (int from = 3; from <= 8; from++) for (int len : new int[]{1, 3, 8}) for (int kind = 0; kind < 3; kind++) for (int op = 0; op < 3; op++) {
            final int f = from, l = len, k = kind, o = op;
            jobs.add(() -> {
                Robot r = new Robot(tmpDir()); r.start(); r.opMode = o > 0; r.stubborn = o == 2;
                // kind 0: lost. 1: done, reply lost. 2: reply lost at once and the command arrives 1.2 s later.
                String gap = "C='" + Script.path(r.root) + "/calls'; echo x >> $C; n=$(wc -l < $C)\nif [ $n -ge " + f + " ] && [ $n -lt " + (f + l) + " ]; then\n"
                        + (k == 0 ? "" : k == 1 ? Script.ADB + " \"$@\" >/dev/null 2>&1\n"
                        : "(sleep 1.2; " + Script.ADB + " \"$@\") >/dev/null 2>&1 &\n") + "echo 'error: closed'; exit 1; fi";
                String lie = check(r, adb(r, gap), 2, o != 1);
                if (lie == null && k == 2) { Thread.sleep(1500); }
                r.close(); return lie == null ? null : "[from " + f + " for " + l + " kind " + k + " opmode " + o + "] " + lie;
            });
        }
        all(jobs, "link gaps");
    }

    /**
     * Found in review: the app restarts around the deadline, after one more beat the laptop has not read.
     * The old answer is still there when the new app has already started the bundle.
     */
    @Test public void aRestartAtTheDeadlineIsNotCalledWaiting() throws Exception {
        Robot r = new Robot(tmpDir()); r.stuck = true; r.start();
        Path flag = r.root.resolve("flag"), done = r.root.resolve("done"), t0 = r.root.resolve("t0");
        // Holds the first read of the answer that comes 1.8 s after the first one, until the app has restarted.
        String hold = "case \"$*\" in *answers/*) now=$(perl -MTime::HiRes=time -e 'printf \"%d\",time*1000'); [ -f '" + Script.path(t0) + "' ] || echo $now > '" + Script.path(t0) + "'\n"
                + "if [ $((now - $(cat '" + Script.path(t0) + "'))) -ge 1800 ] && [ ! -f '" + Script.path(done) + "' ]; then : > '" + Script.path(flag) + "'; while [ ! -f '" + Script.path(done) + "' ]; do sleep 0.05; done; fi;; esac";
        Thread restart = new Thread(() -> {
            try {
                while (!Files.exists(flag)) Thread.sleep(10);
                r.close();
                Path answer; try (java.util.stream.Stream<Path> s = Files.list(r.root.resolve("shared/answers"))) { answer = s.findFirst().get(); }
                String old = new String(Files.readAllBytes(answer), "UTF-8");
                Files.write(answer, old.replaceAll("beat \\d+", "beat 999999").getBytes("UTF-8"));
                r.stuck = false;
                // The new app has started, and has not looked at the shared folder yet.
                new Engine(new DiskFs(r.root.resolve("private")), keys, APP, LIBS, r).boot();
                Files.createFile(done);
            } catch (Exception e) { e.printStackTrace(); }
        });
        restart.setDaemon(true); restart.start();
        assertNull(check(r, adb(r, hold), 2, true));
        assertTrue("the restart never happened", Files.exists(done) && !r.loaded.equals("base"));
    }

    /** A library changed, the person did the normal install, and runs kload before the new app has written its status. */
    @Test public void rightAfterAnInstallWithNewLibraries() throws Exception {
        Robot r = new Robot(tmpDir()); r.libs = Bytes.sha256("older libs".getBytes("UTF-8")); r.start(); r.close(); // the old app is gone, its status file stays
        try { new Deploy(new Adb(adb(r, ""), null), x -> { }).run(LIBS, "", () -> Collections.singletonMap("code.jar", new byte[5]), key); fail(); }
        catch (Deploy.Stop e) { assertTrue(e.getMessage(), e.getMessage().contains("wait until the app is up")); }
    }

    /** Another laptop's clock is a day ahead. Sends from this one must still work. */
    @Test public void aLaptopWithAClockThatIsBehindCanStillSend() throws Exception {
        Robot r = new Robot(tmpDir()); r.start();
        long ahead = System.currentTimeMillis() + 86400000L;
        r.engine.accept(Bundle.sign(ahead, LIBS, "", Collections.singletonMap("code.jar", new byte[9]), key));
        // The robot writes its status a moment later. A laptop that reads the old one is rightly refused, and would be a different test.
        for (int i = 0; i < 500 && !new String(Files.readAllBytes(r.root.resolve("shared/status")), "UTF-8").contains("highest " + ahead); i++) Thread.sleep(20);
        assertNull(check(r, adb(r, ""), 3, true)); assertTrue(kinds.toString(), kinds.contains("ok")); r.close();
    }
}
