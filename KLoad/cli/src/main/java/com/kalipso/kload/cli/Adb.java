package com.kalipso.kload.cli;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.TimeUnit;

/** Runs adb. Every call has a time limit, because adb can hang when the Wi-Fi drops. */
public final class Adb {
    public static final class Result {
        public final int code;
        public final String out;

        Result(int code, String out) {
            this.code = code;
            this.out = out;
        }
    }

    private final String adb;
    private String serial;
    private RunLog log = RunLog.off();
    private String lastLogged = "";
    private int repeats = 0;

    public Adb(String adb, String serial) {
        this.adb = adb;
        this.serial = serial;
    }

    void logTo(RunLog log) {
        this.log = log;
    }

    boolean hasRobot() {
        return serial != null;
    }

    String version() throws IOException, InterruptedException {
        return run(10, "version").out.trim().replace('\n', ' ');
    }

    /** Picks the one connected robot, or explains why it can't. */
    public void choose() throws IOException, InterruptedException, Deploy.Stop {
        if (serial != null) return;
        List<String> ready = new ArrayList<>();
        StringBuilder other = new StringBuilder();
        for (String line : run(10, "devices").out.split("\n")) {
            String[] p = line.trim().split("\\s+");
            if (p.length != 2) continue;
            if (p[1].equals("device")) ready.add(p[0]);
            else other.append(' ').append(p[0]).append(" is ").append(p[1]).append('.');
        }
        if (ready.isEmpty()) {
            throw new Deploy.Stop(Deploy.NO_ANSWER, "No robot is connected to adb." + other
                    + " Join the robot's Wi-Fi and run: adb connect 192.168.43.1:5555");
        }
        if (ready.size() > 1) {
            throw new Deploy.Stop(Deploy.NO_ANSWER, "More than one device is connected: " + ready + ". Choose one with -Pkload.serial=<id> after gradlew kload, or --serial <id>");
        }
        serial = ready.get(0);
        log.line("robot found " + (serial.contains(":") ? "over Wi-Fi" : "over USB"));
    }

    public Result shell(int seconds, String command) throws IOException, InterruptedException {
        return run(seconds, "shell", command);
    }

    public Result push(int seconds, String local, String remote) throws IOException, InterruptedException {
        return run(seconds, "push", local, remote);
    }

    Result pull(int seconds, String remote, String local) throws IOException, InterruptedException {
        return run(seconds, "pull", remote, local);
    }

    private Result run(int seconds, String... args) throws IOException, InterruptedException {
        long start = System.nanoTime();
        Result r;
        try {
            r = call(seconds, args);
        } catch (IOException e) {
            log.line("adb " + args[0] + " did not start: " + e.getMessage());
            throw e;
        }
        // Waiting for an answer asks the same thing many times. Only changes are worth a line.
        String what = "adb " + args[0] + (args[0].equals("shell") ? " " + args[1].split(" ")[0] : "") + "  exit " + r.code
                + (r.code == 0 ? "" : "  " + r.out.trim());
        if (what.equals(lastLogged)) {
            repeats++;
            return r;
        }
        endRepeats();
        lastLogged = what;
        log.line(what + "  " + (System.nanoTime() - start) / 1_000_000 + " ms");
        return r;
    }

    void endRepeats() {
        if (repeats > 0) log.line("  the same " + repeats + " more times");
        repeats = 0;
        lastLogged = "";
    }

    private Result call(int seconds, String... args) throws IOException, InterruptedException {
        List<String> cmd = new ArrayList<>();
        cmd.add(adb);
        if (serial != null) cmd.addAll(Arrays.asList("-s", serial));
        cmd.addAll(Arrays.asList(args));
        final Process p = new ProcessBuilder(cmd).redirectErrorStream(true).start();
        p.getOutputStream().close();
        final ByteArrayOutputStream out = new ByteArrayOutputStream();
        Thread reader = new Thread(() -> {
            byte[] b = new byte[8192];
            try (InputStream in = p.getInputStream()) {
                for (int n; (n = in.read(b)) > 0; ) {
                    synchronized (out) {
                        out.write(b, 0, n);
                    }
                }
            } catch (IOException ignored) {
                // The process was stopped.
            }
        });
        reader.setDaemon(true);
        reader.start();
        if (!p.waitFor(seconds, TimeUnit.SECONDS)) {
            p.destroyForcibly();
            return new Result(-1, "adb did not finish in " + seconds + " s");
        }
        reader.join(2000);
        synchronized (out) {
            // Old adb versions send \r\n from the shell.
            return new Result(p.exitValue(), new String(out.toByteArray(), "UTF-8").replace("\r", ""));
        }
    }
}
