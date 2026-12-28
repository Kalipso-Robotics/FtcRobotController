package com.kalipso.kload.cli;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.kalipso.kload.Bytes;
import com.kalipso.kload.Journal;
import com.kalipso.kload.Keys;
import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.TimeUnit;
import java.util.stream.Collectors;
import java.util.stream.Stream;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

/** The whole command in its own process, as a person runs it, and the file it leaves behind. */
public class LogTest {
    @Rule
    public final TemporaryFolder tmp = new TemporaryFolder();
    private Path home, classes, key;
    private Keys keys;
    private String libs, publicKey, adb;
    private FakeRobot robot;

    @Before
    public void start() throws Exception {
        home = tmp.newFolder("home").toPath();
        key = home.resolve(".kload/signing.key");
        String line = KeyFile.create(key, "sams-laptop");
        publicKey = line.split(" ")[1];
        keys = Keys.parse(line);
        // One small hot class is enough.
        classes = tmp.newFolder("classes").toPath();
        Path src = tmp.getRoot().toPath().resolve("Drive.java");
        Files.write(src, "package org.team; public class Drive { public int x() { return 1; } }".getBytes(Bytes.UTF8));
        assertEquals(0, javax.tools.ToolProvider.getSystemJavaCompiler().run(null, null, null, "--release", "8", "-Xlint:-options",
                "-d", classes.toString(), src.toString()));
        libs = Pack.fingerprint(Collections.singletonList(src), Collections.singletonList(classes), "org.team");
        robot = new FakeRobot(tmp.getRoot().toPath().resolve("robot"), keys, libs).start();
        adb = Script.write(tmp.getRoot().toPath().resolve("adb"), "exec " + Script.ADB + " \"$@\"");
    }

    @After
    public void stop() throws Exception {
        robot.close();
    }

    private Process run(String mode, String... more) throws Exception {
        String src = tmp.getRoot().toPath().resolve("Drive.java").toString();
        List<String> cmd = new ArrayList<>(Arrays.asList(System.getProperty("java.home") + "/bin/java", "-Duser.home=" + home, "-Duser.name=sam",
                "-cp", System.getProperty("java.class.path"), "com.kalipso.kload.cli.Main"));
        if (more.length > 0 && more[0].equals("log")) {
            cmd.add("log");
        } else {
            cmd.addAll(Arrays.asList("deploy", "--hot", "org.team", "--classes", classes.toString(), "--fixed", src,
                    "--d8", System.getProperty("d8.jar"), "--android", System.getProperty("android.jar"), "--classpath", classes.toString(),
                    "--cache", tmp.getRoot() + "/cache", "--wait", "3", "--confirm", "true"));
        }
        cmd.addAll(Arrays.asList("--adb", adb));
        if (mode.equals("hang") && Script.WINDOWS) {
            cmd.addAll(0, Arrays.asList("python3", System.getProperty("ctrl.c"), stopNow().toString()));
        } else if (mode.equals("hang")) {
            // A background check can inherit an ignored SIGINT. Give this JVM the same
            // signal handling as a foreground command. exec keeps the pid we interrupt.
            cmd.addAll(0, Arrays.asList("python3", "-c", "import os, signal, sys; "
                    + "signal.signal(signal.SIGINT, signal.SIG_DFL); os.execv(sys.argv[1], sys.argv[1:])"));
        }
        ProcessBuilder b = new ProcessBuilder(cmd).redirectErrorStream(true).redirectOutput(new File(tmp.getRoot(), "screen"));
        b.environment().put("FAKE_ROOT", Script.path(robot.shared));
        b.environment().put("FAKE_MODE", mode);
        for (int i = 1; i < more.length; i += 2) b.environment().put(more[i], more[i + 1]);
        return b.start();
    }

    /** On Windows, Ctrl-C is pressed when this file appears. */
    private Path stopNow() {
        return tmp.getRoot().toPath().resolve("stop-now");
    }

    private int finish(Process p) throws Exception {
        assertTrue(p.waitFor(90, TimeUnit.SECONDS));
        return p.exitValue();
    }

    private String screen() throws Exception {
        return new String(Files.readAllBytes(tmp.getRoot().toPath().resolve("screen")), Bytes.UTF8);
    }

    private List<Path> logs() throws Exception {
        try (Stream<Path> s = Files.list(home.resolve(".kload/logs"))) {
            return s.filter(p -> p.toString().endsWith(".log")).sorted().collect(Collectors.toList());
        }
    }

    /** The newest log, after checking that nothing private is in it. */
    private String log() throws Exception {
        List<Path> all = logs();
        String s = new String(Files.readAllBytes(all.get(all.size() - 1)), Bytes.UTF8);
        assertTrue(screen(), screen().contains(all.get(all.size() - 1).toString()));
        String secret = new String(Files.readAllBytes(key), Bytes.UTF8).trim();
        for (String never : new String[]{secret.substring(20, 60), publicKey.substring(60, 100), home.toString(), "sams-laptop", "Pit WiFi", "hunter2"}) {
            assertFalse("the log has " + never + ":\n" + s, s.contains(never));
        }
        assertFalse(s, java.util.regex.Pattern.compile("[0-9a-f]{33}").matcher(s).find());
        assertFalse(s, java.util.regex.Pattern.compile("(?i)\\bsam\\b").matcher(s).find());
        assertEquals(s, 1, s.split("RESULT ", -1).length - 1);
        return s;
    }

    private static void has(String log, String... all) {
        for (String one : all) assertTrue("no \"" + one + "\" in:\n" + log, log.contains(one));
    }

    @Test
    public void aGoodRunTellsBothSides() throws Exception {
        Files.write(robot.root.resolve("logcat"), ("12-01 10:00:00.000  100  120 I KLoad   : running abc, wifi ssid=\"Pit WiFi\" password: hunter2\n"
                + "12-01 10:00:01.000  100  130 I Other   : someone else's line\n"
                + "12-01 10:00:02.000  100  100 E AndroidRuntime: FATAL EXCEPTION: main\n"
                + "12-01 10:00:02.000  100  100 E AndroidRuntime: java.lang.Error: not about us\n"
                + "12-01 10:00:02.500  100  100 E AndroidRuntime: FATAL EXCEPTION: Thread-9\n"
                + "12-01 10:00:02.500  100  100 E AndroidRuntime: Process: com.qualcomm.ftcrobotcontroller, PID: 100\n"
                + "12-01 10:00:02.500  100  100 E AndroidRuntime: java.lang.NullPointerException: in team code\n"
                + "12-01 10:00:03.000  100  100 E AndroidRuntime: FATAL EXCEPTION: K Load\n"
                + "12-01 10:00:03.000  100  100 E AndroidRuntime: java.lang.Error: at /home/sam/x\n").getBytes(Bytes.UTF8));
        assertEquals(0, finish(run("ok")));
        String s = log();
        has(s, "K Load " + Main.VERSION, "Java ", "Android Debug Bridge", "changed classes: 1", "done  connect", "done  push", "exit 0",
                "done  restart and health check", "RESULT exit 0. Running on the robot: " + robot.loaded.substring(0, 12),
                "| ", "received " + robot.loaded.substring(0, 12), "signature, file hashes, libraries", "loaded in", "confirmed",
                "robot clock minus laptop clock: ", "ssid=<hidden> password: <hidden>", "FATAL EXCEPTION: K Load", "at ~/x", "NullPointerException: in team code");
        String size = Files.size(robot.root.resolve("private/bundles").resolve(robot.loaded)) + " bytes";
        has(screen(), "[2/4] Sending " + size, "[4/4]", "KLOAD: SUCCESS", "Runs your new code, " + robot.loaded.substring(0, 12));
        has(s, "sending " + size, "are fine, " + size);
        assertFalse(s, s.contains("someone else") || s.contains("not about us"));
        // The next run copies only what is new.
        assertEquals(0, finish(run("ok")));
        assertFalse(log(), log().contains("running the installed app"));
        // And a fetch copies everything, without sending code.
        String before = robot.loaded;
        assertEquals(0, finish(run("ok", "log")));
        has(log(), "running the installed app", "RESULT fetched the robot's log");
        assertEquals(before, robot.loaded);
    }

    @Test
    public void refusalsAndFailuresAreInIt() throws Exception {
        assertEquals(1, finish(run("flip")));
        has(log(), "RESULT exit 1. PUSH FAILED. Your new code is not running. Robot says refused", "| ", "told the laptop about", "refused");
        has(screen(), "KLOAD: PUSH FAILED", "Not changed by this push");
        assertEquals(4, finish(run("cut")));
        has(log(), "adb push  exit 1", "connection reset", "RESULT exit 4. The upload failed");
        has(screen(), "KLOAD: NOT CONFIRMED", "The upload failed");
        assertEquals(4, finish(run("nobody")));
        has(log(), "ROBOT LOG MISSING: no robot was connected", "RESULT exit 4. No robot is connected");
        robot.codeThrows = true;
        assertEquals(1, finish(run("ok")));
        has(log(), "TeamCode is broken", "RESULT exit 1");
        has(screen(), "KLOAD: PUSH FAILED", "TeamCode is broken", "Runs no team code");
    }

    @Test
    public void unpluggedHalfWaySaysThatTheRobotSideIsMissing() throws Exception {
        assertEquals(4, finish(run("ok", "deploy", "FAKE_LOSE", "4 before", "FAKE_CALLS", Script.path(tmp.getRoot().toPath()) + "/calls")));
        has(log(), "device offline", "ROBOT LOG MISSING", "RESULT exit 4");
    }

    @Test
    public void ctrlCLeavesALog() throws Exception {
        Process p = run("hang");
        for (int i = 0; i < 400 && !(Files.exists(home.resolve(".kload/logs")) && !logs().isEmpty()
                && new String(Files.readAllBytes(logs().get(0)), Bytes.UTF8).contains("start push")); i++) Thread.sleep(50);
        if (Script.WINDOWS) Files.createFile(stopNow());
        else assertEquals(0, new ProcessBuilder("kill", "-INT", String.valueOf(p.pid())).start().waitFor());
        assertEquals(130, finish(p));
        String s = new String(Files.readAllBytes(logs().get(0)), Bytes.UTF8);
        has(s, "start push", "RESULT stopped before it finished");
    }

    @Test
    public void afterAPowerCutTheNextRunBringsTheWholeStory() throws Exception {
        assertEquals(0, finish(run("ok")));
        robot.close();
        Files.write(robot.shared.resolve(Journal.NAME), "2026-01-01 00:00:00.0".getBytes(Bytes.UTF8), java.nio.file.StandardOpenOption.APPEND);
        robot.start();
        assertEquals(0, finish(run("ok")));
        has(log(), "start: current ", "(confirmed)", "confirmed");
    }

    @Test
    public void noLogFolderNeverStopsADeploy() throws Exception {
        Files.write(home.resolve(".kload/logs"), new byte[1]); // A file where the folder should be.
        assertEquals(0, finish(run("ok")));
        assertTrue(screen(), screen().contains("no log for this run") && screen().contains("KLOAD: SUCCESS"));
        Files.delete(home.resolve(".kload/logs"));
        // And a robot whose own log can't be written.
        Files.deleteIfExists(robot.shared.resolve(Journal.NAME));
        Files.createDirectories(robot.shared.resolve(Journal.NAME + "/x"));
        assertEquals(0, finish(run("ok")));
        has(log(), "ROBOT LOG MISSING", "RESULT exit 0");
    }

    @Test
    public void aFullDiskOnlyEndsTheLog() {
        RunLog log = RunLog.on(Path.of("/dev/full"));
        if (!Files.exists(Path.of("/dev/full"))) return; // Only Linux has one.
        log.line("x");
        assertEquals(null, log.file());
        log.line("y");
        log.end("z");
    }

    @Test
    public void onlyTheNewestFiftyStay() throws Exception {
        Path dir = tmp.newFolder().toPath();
        for (int i = 0; i < 60; i++) RunLog.in(dir).end("run " + i);
        try (Stream<Path> s = Files.list(dir)) {
            List<Path> logs = s.filter(p -> p.toString().endsWith(".log")).sorted().collect(Collectors.toList());
            assertEquals(RunLog.KEEP, logs.size());
            assertTrue(new String(Files.readAllBytes(logs.get(49)), Bytes.UTF8).contains("run 59"));
        }
        assertEquals("*\n", new String(Files.readAllBytes(dir.resolve(".gitignore")), Bytes.UTF8));
    }
}
