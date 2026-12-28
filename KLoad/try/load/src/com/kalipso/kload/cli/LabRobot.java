package com.kalipso.kload.cli;

import com.kalipso.kload.*;
import com.qualcomm.robotcore.eventloop.opmode.*;
import java.io.*;
import java.net.*;
import java.nio.file.*;
import java.util.*;
import java.util.jar.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * The robot app of K Load's test page, as its own process, so a crash or a pulled plug is real.
 * K Load's engine, desk and journal are the ones that go on a hub. Loading classes from a jar and running OpModes are pretend.
 * Arguments: robot folder, id of the full install, healthy milliseconds.
 */
public final class LabRobot implements Host {
    static final String LIBS = Bytes.sha256("the test page".getBytes(Bytes.UTF8));
    private final Path root;
    private final Journal journal;
    private final PrintStream wire = new PrintStream(new FileOutputStream(FileDescriptor.out), true);
    private final Map<String, Class<?>> opModes = new TreeMap<>();
    private final Map<String, String> shown = new LinkedHashMap<>();
    private volatile String version = "";
    private volatile String active = "", error = "";
    private OpMode op;
    private boolean restartDue;

    private LabRobot(Path root) {
        this.root = root;
        journal = new Journal(root.resolve("shared").toFile());
    }

    public static void main(String[] a) throws Exception {
        LabRobot r = new LabRobot(Path.of(a[0]));
        // Team code can print. Its words must not look like ours.
        System.setOut(new PrintStream(new OutputStream() {
            private final ByteArrayOutputStream line = new ByteArrayOutputStream();
            @Override public synchronized void write(int b) { if (b == '\n') { r.send("print", line.toString()); line.reset(); } else line.write(b); }
        }, true));
        r.run(a[1], Long.parseLong(a[2]));
    }

    private void run(String app, long healthy) throws Exception {
        Files.createDirectories(root.resolve("shared"));
        Keys keys = Keys.parse(new String(Files.readAllBytes(root.resolve("kload.keys")), Bytes.UTF8));
        Engine engine = null;
        Watch watch = null;
        Thread ears = new Thread(this::listen);
        ears.setDaemon(true);
        ears.start();
        for (int n = 0; ; n++) {
            if (engine == null || restartDue) {
                restartDue = false;
                engine = new Engine(new DiskFs(root.resolve("private")), keys, app, LIBS, this);
                engine.boot();
                watch = new Watch(engine, new Desk(new DiskFs(root.resolve("shared")), engine), healthy);
            }
            synchronized (this) { if (op != null) turn(() -> op.loop()); }
            if (n % 4 == 0) {
                String trouble = watch.step(!active.isEmpty(), System.nanoTime() / 1_000_000);
                if (trouble != null) send("note", trouble);
                report(engine);
            }
            Thread.sleep(50);
        }
    }

    private void listen() {
        try (BufferedReader in = new BufferedReader(new InputStreamReader(System.in))) {
            for (String s; (s = in.readLine()) != null; ) {
                synchronized (this) {
                    if (s.startsWith("start ") && op == null) begin(s.substring(6));
                    if (s.equals("stop")) stopOpMode();
                }
            }
        } catch (IOException e) {
            // The page went away.
        }
        Runtime.getRuntime().halt(0);
    }

    private void begin(String name) {
        Class<?> c = opModes.get(name);
        if (c == null) return;
        error = "";
        shown.clear();
        active = name;
        turn(() -> {
            op = (OpMode) c.getDeclaredConstructor().newInstance();
            op.telemetry = new Telemetry() {
                @Override public void addData(String k, Object v) { shown.put(k, String.valueOf(v)); }
                @Override public void addLine(String l) { shown.put(l, ""); }
                @Override public boolean update() { return true; }
            };
            op.init();
            op.resetRuntime();
            op.start();
        });
    }

    private interface Step { void run() throws Exception; }

    /** On a robot, an exception in an OpMode stops the OpMode, not the app. */
    private void turn(Step s) {
        try {
            s.run();
        } catch (Throwable t) {
            Throwable why = t instanceof java.lang.reflect.InvocationTargetException && t.getCause() != null ? t.getCause() : t;
            error = active + " stopped: " + why;
            op = null;
            active = "";
        }
    }

    @Override public void load(Bundle b) throws Exception {
        Path jar = root.resolve("private").resolve("run-" + b.id.substring(0, 12) + ".jar");
        Files.write(jar, b.files().get("code.jar"));
        open(jar);
        version = b.note;
    }

    @Override public void loadBase() {
        try {
            open(root.resolve("base.jar"));
        } catch (Exception | LinkageError e) {
            send("note", "the full install itself does not load: " + e);
        }
        version = "The full install";
    }

    @Override public void loadNothing(String why) {
        opModes.clear();
        version = "No team code";
    }

    private void open(Path jar) throws Exception {
        URLClassLoader loader = new URLClassLoader(new URL[] {jar.toUri().toURL()}, LabRobot.class.getClassLoader());
        Map<String, Class<?>> found = new TreeMap<>();
        try (JarFile j = new JarFile(jar.toFile())) {
            for (JarEntry e : Collections.list(j.entries())) {
                if (!e.getName().endsWith(".class")) continue;
                Class<?> c = Class.forName(e.getName().replace('/', '.').replace(".class", ""), true, loader);
                TeleOp t = c.getAnnotation(TeleOp.class);
                Autonomous u = c.getAnnotation(Autonomous.class);
                if (!OpMode.class.isAssignableFrom(c) || t == null && u == null) continue;
                String n = t != null ? t.name() : u.name();
                found.put(n.isEmpty() ? c.getSimpleName() : n, c);
            }
        }
        opModes.clear();
        opModes.putAll(found);
    }

    /** Pretend: the engine, the desk and the team's classes are new, but the process stays. */
    @Override public void restart() { restartDue = true; }

    @Override public byte[] installedSources() { return null; }

    @Override public String opMode() { return active.isEmpty() ? null : active; }

    @Override public synchronized boolean stopOpMode() {
        if (op != null) { OpMode last = op; turn(last::stop); op = null; active = ""; shown.clear(); }
        return true;
    }

    @Override public boolean whenIdle(Runnable action) {
        synchronized (this) {
            if (!active.isEmpty()) return false;
            action.run();
            return true;
        }
    }

    @Override public void tell(String m) { send("tell", m); }
    @Override public void note(String m) { journal.note(m); send("note", m); }

    private synchronized void report(Engine e) {
        StringBuilder b = new StringBuilder("{\"version\":" + Json.of(version) + ",\"hot\":" + !e.running().equals("base") + ",\"phase\":" + Json.of(e.running().equals("none") ? "stopped" : e.phase(e.running())[0])
                + ",\"active\":" + Json.of(active) + ",\"error\":" + Json.of(error) + ",\"opModes\":" + Json.of(opModes.keySet()) + ",\"shown\":[");
        String comma = "";
        for (Map.Entry<String, String> x : shown.entrySet()) { b.append(comma).append(Json.of(Arrays.asList(x.getKey(), x.getValue()))); comma = ","; }
        send("state", b.append("]}").toString());
    }

    private synchronized void send(String kind, String text) { wire.println("\u0001" + kind + "\t" + text.replace('\n', ' ').replace('\r', ' ')); }

    static final class Json {
        static String of(String s) {
            StringBuilder b = new StringBuilder("\"");
            for (char c : s.toCharArray()) { if (c == '"' || c == '\\') b.append('\\').append(c); else if (c < 32 || c == '<' || c > 126) b.append(String.format("\\u%04x", (int) c)); else b.append(c); }
            return b.append('"').toString();
        }
        static String of(Collection<String> l) { StringJoiner j = new StringJoiner(",", "[", "]"); for (String s : l) j.add(of(s)); return j.toString(); }
    }
}
