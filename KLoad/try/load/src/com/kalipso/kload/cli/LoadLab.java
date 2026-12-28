package com.kalipso.kload.cli;

import com.kalipso.kload.Bytes;
import com.sun.net.httpserver.*;
import java.io.*;
import java.net.*;
import java.nio.file.*;
import java.security.SecureRandom;
import java.util.*;
import java.util.concurrent.*;
import java.util.jar.*;
import java.util.regex.*;
import java.util.stream.*;
import javax.tools.*;

/**
 * K Load's test page: a code box, the real send command, and a pretend robot you can crash, unplug or cut off.
 * It compiles and runs what you type, so it only listens on this computer and only answers its own page.
 * Arguments: folder of the page, folder for its files, port, "quiet" to not open a browser.
 */
public final class LoadLab {
    private static final int HEALTHY = 4000;
    private final Path web, home, robot;
    private final String token = new java.math.BigInteger(128, new SecureRandom()).toString(16);
    private final List<String> log = new ArrayList<>();
    private int logStart = 0;
    private String state = "null", sending = "", result = "", kind = "";
    private int sends = 0;
    private Process app;
    private boolean power = true, wifi = true;
    private int crashes = 0;
    private long started;
    private final ExecutorService one = Executors.newSingleThreadExecutor(r -> { Thread t = new Thread(r); t.setDaemon(true); return t; });

    private LoadLab(Path web, Path home) { this.web = web; this.home = home; this.robot = home.resolve("robot"); }

    public static void main(String[] a) throws Exception {
        LoadLab lab = new LoadLab(Path.of(a[0]), Path.of(a[1]).toAbsolutePath());
        int port = a.length > 2 ? Integer.parseInt(a[2]) : 8004;
        HttpServer s = null;
        for (int p = port; s == null; p++) try { s = HttpServer.create(new InetSocketAddress(InetAddress.getLoopbackAddress(), p), 0); port = p; } catch (BindException e) { if (p > port + 20) throw e; }
        lab.clean();
        lab.install(new String(Files.readAllBytes(lab.web.resolve("first.java.txt")), Bytes.UTF8));
        final int at = port;
        s.createContext("/", x -> lab.answer(x, at));
        s.setExecutor(Executors.newFixedThreadPool(4, r -> { Thread t = new Thread(r); t.setDaemon(true); return t; }));
        s.start();
        Runtime.getRuntime().addShutdownHook(new Thread(() -> { Process p = lab.app; if (p != null) p.destroyForcibly(); }));
        String url = "http://localhost:" + port;
        System.out.println("K Load test page: " + url + "\nClose this window to stop it.");
        if (!(a.length > 3 && a[3].equals("quiet"))) show(url);
        Thread.currentThread().join();
    }

    static void show(String url) {
        String os = System.getProperty("os.name").toLowerCase();
        try { new ProcessBuilder(os.contains("mac") ? new String[] {"open", url} : os.contains("win") ? new String[] {"cmd", "/c", "start", "", url} : new String[] {"xdg-open", url}).start(); }
        catch (IOException e) { System.out.println("Open that address in a browser."); }
    }

    private void answer(HttpExchange x, int port) throws IOException {
        try {
            String host = String.valueOf(x.getRequestHeaders().getFirst("Host")), path = x.getRequestURI().getPath();
            if (!host.equals("localhost:" + port) && !host.equals("127.0.0.1:" + port)) { reply(x, 403, "text/plain", "wrong host"); return; }
            if (x.getRequestMethod().equals("GET") && !path.equals("/state")) {
                String name = path.equals("/") ? "index.html" : path.substring(1);
                if (!name.matches("[a-z-]+\\.(html|js|txt|svg|woff2)|first\\.java\\.txt") || !Files.exists(web.resolve(name))) { reply(x, 404, "text/plain", "not here"); return; }
                byte[] b = Files.readAllBytes(web.resolve(name));
                if (name.endsWith(".html")) b = new String(b, Bytes.UTF8).replace("LAB_TOKEN", token).getBytes(Bytes.UTF8);
                reply(x, 200, name.endsWith("html") ? "text/html; charset=utf-8" : name.endsWith("js") ? "text/javascript" : name.endsWith("svg") ? "image/svg+xml" : "text/plain; charset=utf-8", b);
                return;
            }
            if (!token.equals(x.getRequestHeaders().getFirst("X-Lab"))) { reply(x, 403, "text/plain", "wrong page"); return; }
            if (path.equals("/state")) { reply(x, 200, "application/json", now(x.getRequestURI().getQuery())); return; }
            byte[] raw = x.getRequestBody().readNBytes(400_000);
            act(path, new String(raw, Bytes.UTF8));
            reply(x, 200, "application/json", "{}");
        } catch (Exception e) {
            reply(x, 400, "text/plain", String.valueOf(e.getMessage()));
        } finally {
            x.close();
        }
    }

    private static void reply(HttpExchange x, int code, String type, String s) throws IOException { reply(x, code, type, s.getBytes(Bytes.UTF8)); }
    private static void reply(HttpExchange x, int code, String type, byte[] b) throws IOException {
        x.getResponseHeaders().set("Content-Type", type);
        x.getResponseHeaders().set("Cache-Control", "no-store");
        x.getResponseHeaders().set("X-Frame-Options", "DENY");
        x.sendResponseHeaders(code, b.length == 0 ? -1 : b.length);
        x.getResponseBody().write(b);
    }

    private synchronized String now(String query) {
        int from = query == null ? 0 : Integer.parseInt(query.replaceAll("\\D", ""));
        return "{\"power\":" + power + ",\"wifi\":" + wifi + ",\"up\":" + (app != null && app.isAlive()) + ",\"app\":" + state + ",\"sending\":" + LabRobot.Json.of(sending) + ",\"result\":" + LabRobot.Json.of(result)
                + ",\"kind\":" + LabRobot.Json.of(kind) + ",\"sends\":" + sends + ",\"next\":" + (logStart + log.size()) + ",\"log\":" + LabRobot.Json.of(log.subList(Math.min(log.size(), Math.max(0, from - logStart)), log.size())) + "}";
    }

    private synchronized void say(String who, String text) {
        log.add(java.time.LocalTime.now().toString().substring(0, 8) + "\t" + who + "\t" + text);
        if (log.size() > 1500) { log.subList(0, 500).clear(); logStart += 500; }
    }

    private void act(String path, String body) throws Exception {
        switch (path) {
            case "/send": synchronized (this) { if (!sending.isEmpty()) return; sending = "Checking your code"; result = kind = ""; } one.execute(() -> send(body)); return;
            case "/install": synchronized (this) { if (!sending.isEmpty()) return; sending = "Full install"; result = kind = ""; }
                one.execute(() -> { try { install(body); end("done", "Full install finished. Code sent before it is gone."); } catch (Exception e) { end("bad", e.getMessage()); } }); return;
            case "/power": flip("power-off", body.equals("off")); synchronized (this) { power = body.equals("on"); say("you", power ? "turned the robot on" : "pulled the robot's power"); crashes = 0; if (power) boot(); else kill(); } return;
            case "/wifi": flip("wifi-off", body.equals("off")); synchronized (this) { wifi = body.equals("on"); say("you", wifi ? "turned the Wi-Fi back on" : "cut the Wi-Fi"); } return;
            case "/start": case "/stop": synchronized (this) { if (app == null || !app.isAlive()) return; say("you", path.equals("/start") ? "started " + body : "stopped the OpMode"); OutputStream o = app.getOutputStream(); o.write((path.equals("/start") ? "start " + body.replace("\n", " ") : "stop").getBytes(Bytes.UTF8)); o.write('\n'); o.flush(); } return;
            default: throw new IOException("unknown button");
        }
    }

    private void flip(String name, boolean on) throws IOException { if (on) Files.write(robot.resolve(name), new byte[0]); else Files.deleteIfExists(robot.resolve(name)); }
    private synchronized void end(String k, String text) { kind = k; result = text; sending = ""; say("laptop", text); }

    private void send(String source) {
        int n;
        synchronized (this) { n = ++sends; say("you", "pressed Send (number " + n + ")"); }
        RunLog file = RunLog.in(home.resolve("logs"));
        Adb adb = new Adb(robot.resolve(windows() ? "adb.bat" : "adb.sh").toString(), null);
        try {
            byte[] jar = compile(source);
            Deploy d = new Deploy(adb, t -> { synchronized (this) { sending = t; } say("laptop", t); });
            d.logTo(file);
            d.answerSeconds = 20;
            d.confirm = true;
            d.run(LabRobot.LIBS, "Send " + n, () -> Collections.singletonMap("code.jar", jar), KeyFile.read(home.resolve("signing.key")));
            file.end("exit 0");
            end("done", "Send " + n + " is running on the robot" + (d.stopped == null ? "" : ". It stopped \"" + d.stopped + "\" first"));
        } catch (Deploy.Stop e) {
            file.end("exit " + e.code + ". " + e.getMessage());
            end(e.code == Deploy.WAITING ? "wait" : "bad", e.getMessage());
        } catch (Exception e) {
            file.end("exit 1. " + e.getMessage());
            end("bad", String.valueOf(e.getMessage()));
        }
        if (file.file() != null) say("laptop", "log of this send: " + home.getFileName() + "/logs/" + file.file().getFileName());
    }

    private static boolean windows() { return System.getProperty("os.name").toLowerCase().contains("win"); }

    /** Compiles like a robot project: one file, Java 8. */
    private byte[] compile(String source) throws Exception {
        JavaCompiler c = ToolProvider.getSystemJavaCompiler();
        if (c == null) throw new IOException("This Java can't compile code. Install a JDK or Android Studio, then open this again.");
        Matcher m = Pattern.compile("public\\s+(?:abstract\\s+|final\\s+)*class\\s+(\\w+)").matcher(source);
        if (!m.find()) throw new IOException("Your code needs a public class.");
        Path out = Files.createTempDirectory(home, "classes");
        try {
            StringWriter said = new StringWriter();
            DiagnosticCollector<JavaFileObject> bad = new DiagnosticCollector<>();
            JavaFileObject f = new SimpleJavaFileObject(URI.create("string:///" + m.group(1) + ".java"), JavaFileObject.Kind.SOURCE) { @Override public CharSequence getCharContent(boolean i) { return source; } };
            boolean ok = c.getTask(said, null, bad, Arrays.asList("--release", "8", "-proc:none", "-Xlint:-options", "-cp", System.getProperty("java.class.path"), "-d", out.toString()), null, Collections.singletonList(f)).call();
            if (!ok) for (Diagnostic<?> d : bad.getDiagnostics()) if (d.getKind() == Diagnostic.Kind.ERROR) throw new IOException("Your code doesn't compile. Line " + d.getLineNumber() + ": " + d.getMessage(Locale.ENGLISH).split("\n")[0] + ". Nothing was sent.");
            if (!ok) throw new IOException("Your code doesn't compile. " + said);
            ByteArrayOutputStream b = new ByteArrayOutputStream();
            try (JarOutputStream j = new JarOutputStream(b); Stream<Path> all = Files.walk(out)) {
                for (Path p : all.filter(Files::isRegularFile).sorted().collect(Collectors.toList())) {
                    JarEntry e = new JarEntry(out.relativize(p).toString().replace('\\', '/'));
                    e.setTime(0);
                    j.putNextEntry(e);
                    j.write(Files.readAllBytes(p));
                    j.closeEntry();
                }
            }
            return b.toByteArray();
        } finally {
            wipe(out);
        }
    }

    /** A normal install: the app itself is new, with this code in it. */
    private void install(String source) throws Exception {
        byte[] jar = compile(source);
        synchronized (this) {
            kill();
            Files.write(robot.resolve("base.jar"), jar);
            // A real build writes its time into the app, so two installs are never the same file.
            Files.write(robot.resolve("install"), Bytes.sha256((System.nanoTime() + Bytes.sha256(jar)).getBytes(Bytes.UTF8)).getBytes(Bytes.UTF8));
            crashes = 0;
            say("robot", "full install");
            if (power) boot();
        }
    }

    private synchronized void boot() throws IOException {
        kill();
        String java = Path.of(System.getProperty("java.home"), "bin", windows() ? "java.exe" : "java").toString();
        Process p = new ProcessBuilder(java, "-Xmx128m", "-XX:TieredStopAtLevel=1", "-cp", System.getProperty("java.class.path"), LabRobot.class.getName(), robot.toString(), new String(Files.readAllBytes(robot.resolve("install")), Bytes.UTF8), "" + HEALTHY)
                .redirectErrorStream(true).start();
        app = p;
        started = System.nanoTime();
        say("robot", "the app is starting");
        Thread t = new Thread(() -> follow(p));
        t.setDaemon(true);
        t.start();
    }

    private void follow(Process p) {
        try (BufferedReader in = new BufferedReader(new InputStreamReader(p.getInputStream(), Bytes.UTF8))) {
            for (String s; (s = in.readLine()) != null; ) {
                int tab = s.indexOf('\t');
                if (!s.startsWith("\u0001") || tab < 0) { if (!s.startsWith("Picked up")) say("team code", s); continue; }
                String k = s.substring(1, tab), v = s.substring(tab + 1);
                if (k.equals("state")) synchronized (this) { if (p == app) state = v; }
                else say(k.equals("print") ? "team code" : k.equals("tell") ? "driver station" : "robot", v);
            }
            p.waitFor();
        } catch (IOException | InterruptedException e) {
            // Killed.
        }
        synchronized (this) {
            if (p != app) return;
            state = "null";
            crashes = System.nanoTime() - started < 3e9 ? crashes + 1 : 1;
            say("robot", "the app crashed");
        }
        try {
            Thread.sleep(900);
            synchronized (this) {
                if (p != app || !power) return;
                if (crashes > 6) { say("robot", "the app keeps crashing, also with its own code. Do a full install with code that works."); return; }
                boot();
            }
        } catch (InterruptedException | IOException e) {
            say("robot", "could not restart: " + e.getMessage());
        }
    }

    private synchronized void kill() { Process p = app; app = null; state = "null"; if (p != null) { p.destroyForcibly(); try { p.waitFor(3, TimeUnit.SECONDS); } catch (InterruptedException e) { Thread.currentThread().interrupt(); } } }

    /** Every start is a new pretend robot with a new key. Logs of earlier sends stay. */
    private void clean() throws Exception {
        if (Files.exists(robot)) wipe(robot);
        Files.createDirectories(robot);
        Files.deleteIfExists(home.resolve("signing.key"));
        String line = KeyFile.create(home.resolve("signing.key"), "test-page");
        Files.write(robot.resolve("kload.keys"), (line + "\n").getBytes(Bytes.UTF8));
        String java = Path.of(System.getProperty("java.home"), "bin", "java").toString(), cp = System.getProperty("java.class.path"), tail = " -XX:TieredStopAtLevel=1 -Xshare:auto -cp ", main = " " + LabAdb.class.getName() + " ";
        Files.write(robot.resolve("adb.bat"), ("@set JAVA_TOOL_OPTIONS=\r\n@\"" + java + "\"" + tail + "\"" + cp + "\"" + main + "\"" + robot + "\" %*\r\n").getBytes(Bytes.UTF8));
        Path sh = robot.resolve("adb.sh");
        Files.write(sh, ("#!/bin/sh\nunset JAVA_TOOL_OPTIONS\nexec " + quote(java) + tail + quote(cp) + main + quote(robot.toString()) + " \"$@\"\n").getBytes(Bytes.UTF8));
        sh.toFile().setExecutable(true);
    }

    private static String quote(String s) { return "'" + s.replace("'", "'\\''") + "'"; }
    private static void wipe(Path dir) throws IOException { try (Stream<Path> s = Files.walk(dir)) { for (Path p : s.sorted(Comparator.reverseOrder()).collect(Collectors.toList())) Files.deleteIfExists(p); } }
}
