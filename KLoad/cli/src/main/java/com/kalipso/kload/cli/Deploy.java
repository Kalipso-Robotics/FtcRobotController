package com.kalipso.kload.cli;

import com.kalipso.kload.Bundle;
import com.kalipso.kload.Desk;
import com.kalipso.kload.Engine;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.security.GeneralSecurityException;
import java.security.PrivateKey;
import java.util.HashMap;
import java.util.Map;
import java.util.UUID;
import java.util.function.Consumer;

/**
 * One deploy, start to finish. It says "running" only after the robot itself said so for this
 * exact bundle.
 */
public final class Deploy {
    public static final int DONE = 0, FAILED = 1, WAITING = 3, NO_ANSWER = 4;
    public static final String FOLDER = "/sdcard/FIRST/kload";
    static final String APP = "com.qualcomm.ftcrobotcontroller";
    /** What Android Studio does after an install. Does nothing if the app runs. */
    /**
     * Android waits at least 5 s before it does what the app asked for, which is to start it again. So the laptop
     * does it as soon as the app is gone. If the link is lost by then, Android still does.
     */
    private static final String START_APP = "pidof " + APP + " || am start -n " + APP + "/org.firstinspires.ftc.robotcontroller.internal.PermissionValidatorWrapper";

    /** Ends a deploy with an exit code and a sentence. */
    public static final class Stop extends Exception {
        private static final long serialVersionUID = 1L;
        public final int code;
        /** The OpMode that the robot stopped for this push, or null. */
        String stopped;

        Stop(int code, String message) {
            super(message);
            this.code = code;
        }
    }

    private final Adb adb;
    private final Consumer<String> say;
    private RunLog log = RunLog.off();
    private boolean handedOver = false;
    /** Wait until the new code has stayed up for its whole health window, and not only until it runs. */
    public boolean confirm = false;
    /** Whether the robot said that this push passed its health window. */
    boolean confirmed;
    /** The OpMode that the robot stopped for this push, or null. */
    String stopped;
    /** How long to wait for the robot's final answer. */
    public int answerSeconds = 90;
    public int pushSeconds = 60;

    public Deploy(Adb adb, Consumer<String> say) {
        this.adb = adb;
        this.say = say;
    }

    void logTo(RunLog log) {
        this.log = log;
        adb.logTo(log);
    }

    private void say(String text) {
        log.line(text);
        say.accept(text);
    }

    /** Makes the files to send. Only asked once the robot answered and has the right libraries. */
    public interface Code {
        Map<String, byte[]> files() throws IOException, InterruptedException;
    }

    /** Names what changed since the install with this fingerprint, for a push that is refused for it. */
    interface Changes {
        String since(String libs) throws IOException;
    }

    Changes changes = libs -> "a library, an asset, a hardware driver or code outside the hot package";

    /** Returns only if the bundle runs, and with {@link #confirm} only if it also passed its health window. */
    public String run(String libs, String note, Code code, PrivateKey key)
            throws Stop, IOException, InterruptedException, GeneralSecurityException {
        handedOver = confirmed = false;
        stopped = null;
        try {
            return send(libs, note, code, key);
        } catch (Stop e) {
            e.stopped = stopped;
            throw e;
        } catch (IOException e) {
            if (!handedOver) throw e;
            // The robot may have it by now, so this is not "it does not run".
            throw new Stop(NO_ANSWER, "adb stopped working, so I can't tell which code will run. Check the robot before you drive. " + e.getMessage());
        }
    }

    private String send(String libs, String note, Code code, PrivateKey key)
            throws Stop, IOException, InterruptedException, GeneralSecurityException {
        long step = log.start("connect");
        adb.choose();
        log.done("connect", step, "");
        step = log.start("robot check");
        Map<String, String> robot = fields(adb.shell(10, "cat " + FOLDER + "/status"));
        if (robot == null || robot.get("app") == null) {
            throw new Stop(NO_ANSWER, "K Load is not answering on this robot. Is the app open, and was it installed with K Load in it?");
        }
        log.done("robot check", step, "installed app " + robot.get("app") + ", highest build " + robot.get("highest") + ", running " + robot.get("running"));
        if (!libs.equals(robot.get("libs"))) {
            throw new Stop(FAILED, "Something a hot load can't change is different from what the robot last reported for its app: "
                    + changes.since(robot.getOrDefault("libs", "")) + ". "
                    + "If you just did a normal install, wait until the app is up and send again. If not, do a normal install.");
        }
        Map<String, byte[]> files = code.files();
        step = log.start("sign");
        // Clocks differ between laptops, so the robot's counter wins when it is ahead.
        long build = Math.max(System.currentTimeMillis(), Long.parseLong(robot.get("highest")) + 1);
        byte[] raw = Bundle.sign(build, libs, note, files, key);
        String id = Bundle.idOf(raw);
        log.done("sign", step, "bundle " + id + ", build " + build + ", " + raw.length + " bytes");
        // Its own name, because two laptops can send the same bundle at the same moment.
        String upload = FOLDER + "/upload/" + id + "-" + UUID.randomUUID();
        String inbox = FOLDER + "/inbox/" + Desk.inboxName(id, robot.get("app"));

        Path tmp = Files.createTempFile("kload", ".kload");
        try {
            tmp.toFile().deleteOnExit(); // For Ctrl-C.
            Files.write(tmp, raw);
            say("sending " + raw.length + " bytes");
            step = log.start("push");
            Adb.Result push = adb.push(pushSeconds, tmp.toString(), upload);
            log.done("push", step, "exit " + push.code);
            if (push.code != 0) {
                adb.shell(10, "rm -f " + upload);
                throw new Stop(NO_ANSWER, "The upload failed. This code is not on the robot, but one you sent earlier may still be waiting to start. " + push.out.trim());
            }
        } finally {
            Files.deleteIfExists(tmp);
        }
        step = log.start("hand over");
        handedOver = true;
        Adb.Result move = adb.shell(10, "mv " + upload + " " + inbox + " && echo moved || echo kept");
        if (move.out.trim().endsWith("kept")) {
            throw new Stop(NO_ANSWER, "The robot could not take the upload. This code will not run, but one you sent earlier may still be waiting to start. " + move.out.trim());
        }
        // Any other reply than "moved" means the link broke. The robot may still have it, so ask.
        boolean moved = move.out.trim().endsWith("moved");
        say(moved ? "restarting the robot app" : "lost the reply, asking the robot what happened");

        log.done("hand over", step, moved ? "" : "no clear reply");
        step = log.start("restart and health check");
        long end = System.nanoTime() + answerSeconds * 1_000_000_000L;
        Map<String, String> last = null;
        String phase = "", why = "", stopping = null;
        // A file left by an app that has since restarted still says "waiting", with a beat that may be new
        // to us. So only changes between reads made after the deadline count, and it takes two.
        String beat = null;
        int beats = 0;
        boolean alive = false; // The robot is answering now.
        while (true) {
            boolean late = System.nanoTime() >= end;
            Map<String, String> a = fields(adb.shell(10, "cat " + FOLDER + "/answers/" + id + "; c=$?; { " + START_APP + "; } >/dev/null 2>&1; exit $c"));
            boolean fresh = a != null && a.get("phase") != null;
            // An app that ended can leave an old answer behind. One that changes is from an app that lives.
            if (fresh && !a.equals(last)) {
                last = a;
            }
            if (late && fresh && a.get("beat") != null) {
                if (beat != null && !beat.equals(a.get("beat"))) beats++;
                beat = a.get("beat");
            }
            alive = beats >= 2 && fresh && a.get("beat") != null;
            if (fresh && !a.get("phase").equals(phase)) {
                phase = a.get("phase");
                why = a.getOrDefault("why", "");
                say(phase + (why.isEmpty() ? "" : ": " + why));
                // The robot says it before it does it. Any later word means that it is done.
                if (phase.equals("stopping")) stopping = why;
                else if (!why.startsWith(Engine.GAVE_UP)) stopped = stopping;
            }
            if (phase.equals("trial") && !confirm) {
                log.done("restart and health check", step, phase);
                return id;
            }
            switch (phase) {
                case "confirmed":
                    confirmed = true;
                    log.done("restart and health check", step, phase);
                    return id;
                case "refused":
                case "failed":
                case "replaced":
                    log.done("restart and health check", step, phase);
                    throw new Stop(FAILED, "PUSH FAILED. Your new code is not running. Robot says " + phase + ": " + why);
                default:
                    Thread.sleep(150);
            }
            // "Still waiting" is only worth saying if the robot said it just now. So wait a little for its next beats.
            // Even then it is old news: an app restart between reads can start the code. So the message says "last answered", never "not running".
            long over = System.nanoTime() - end;
            boolean live = phase.equals("waiting");
            if (over >= 0 && (!live || alive || over >= 5_000_000_000L)) break;
        }
        log.done("restart and health check", step, "no final answer. Last seen: " + (phase.isEmpty() ? "nothing" : phase));
        if (alive && phase.equals("waiting")) {
            throw new Stop(WAITING, "Treat your new code as RUNNING. The robot has it and checked it, and it was still waiting when the robot last answered. It starts when the app restarts. Restart the robot.");
        }
        if (phase.equals("trial")) {
            throw new Stop(NO_ANSWER, "Your new code started, but the robot never said it was healthy. Check the robot.");
        }
        if (phase.equals("loading")) {
            throw new Stop(NO_ANSWER, "Your new code started, but the robot is not finished starting, so its OpModes may not be listed yet. Check the robot.");
        }
        if (phase.isEmpty()) {
            // The robot moves a file away before it reads it. So if this works, the robot never had it.
            Adb.Result back = adb.shell(10, "rm " + inbox + " && echo removed");
            if (back.out.trim().endsWith("removed")) {
                throw new Stop(NO_ANSWER, "The robot did not answer in " + answerSeconds + " s. I took the upload back, so this code will not run. One you sent earlier may still be waiting to start.");
            }
        }
        throw new Stop(NO_ANSWER, "I lost contact with the robot, so I can't tell which code will run. "
                + (phase.isEmpty() ? "" : "Its last word was " + phase + ". ") + "Check the robot before you drive.");
    }

    /** Parses a robot file. Null if it is missing or not complete. */
    static Map<String, String> fields(Adb.Result r) {
        if (r.code != 0 || !r.out.endsWith("\nend\n")) return null;
        Map<String, String> out = new HashMap<>();
        for (String line : r.out.split("\n")) {
            int sp = line.indexOf(' ');
            if (sp > 0) out.put(line.substring(0, sp), line.substring(sp + 1));
        }
        return out;
    }
}
