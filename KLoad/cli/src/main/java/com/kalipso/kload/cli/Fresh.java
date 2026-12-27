package com.kalipso.kload.cli;

import com.kalipso.kload.Bytes;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Fetches only the team's logs that the running code wrote, and says if that code is the code on this
 * laptop. After each push the laptop notes on the robot which log files exist already. Only files that
 * are not in that note are from the new code. A file that is, is never used, also not if it changed:
 * nobody can tell then which rows are new. No clock is used, because a hub's clock can be wrong.
 */
final class Fresh {
    static final String LOGS = "/sdcard/Android/data/" + Deploy.APP + "/files/RobotLogs";
    private static final String BEFORE = Deploy.FOLDER + "/logs-before";
    private static final String LIST = "{ [ ! -d " + LOGS + " ] || ls -ln " + LOGS + "; } && echo end";
    // Android writes 2026-12-27 10:00, a Mac or a PC writes Dec 27 10:00.
    private static final Pattern FILE = Pattern.compile("-\\S+\\s+(?:\\d+\\s+)?\\d+\\s+\\d+\\s+(\\d+)\\s+(?:\\d{4}-\\S+\\s+\\S+|\\S+\\s+\\d+\\s+\\S+)\\s(.+)");
    private static final Pattern SAFE = Pattern.compile("[\\w+-][\\w.+ -]*");
    static final String VERDICT = "VERDICT.txt";
    private static final List<String> OURS = Arrays.asList("verdict.txt", "logcat.txt");

    private Fresh() {
    }

    /** Call it when the new code runs. False if it did not work, and then no log is called fresh. */
    static boolean remember(Adb adb, String id) throws IOException, InterruptedException, Deploy.Stop {
        return adb.shell(15, "{ echo " + id + " " + pid(adb) + " && " + LIST + "; } > " + BEFORE + ".new && mv " + BEFORE + ".new " + BEFORE).code == 0;
    }

    /** Returns the block to show if the logs are from this laptop's code. Every other result is a Stop. */
    static String fetch(Adb adb, Status status, String libs, String mine, Path into) throws IOException, InterruptedException, Deploy.Stop {
        adb.choose();
        // Before the robot answers, and again at the end. So the answer and the logs are from one and the same process.
        String pid = pid(adb);
        List<String> said = status.run(libs, mine);
        if (said.get(0).startsWith("PUSH FAILED")) throw new Deploy.Stop(Deploy.FAILED, "There are no logs of your code. " + said.get(0));
        String running = running(adb);
        String name = running.equals("base") ? "installed" : running.substring(0, 12);
        Path folder = into.resolve("fresh-" + new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss-SSS").format(new Date()) + "-" + name);
        Files.createDirectories(folder);
        // Stands there if this is cut off.
        verdict(folder, "UNKNOWN. Fetching did not finish. Do not use these logs.\n");

        List<String> skipped = new ArrayList<>(), older = new ArrayList<>();
        Note before = running.equals("base") ? null : note(adb, running);
        int got = 0;
        if (before != null) {
            Map<String, Long> now = files(adb.shell(15, LIST), skipped);
            if (now == null) throw lost(folder);
            for (Map.Entry<String, Long> f : now.entrySet()) {
                Long old = before.files.get(f.getKey());
                if (old != null) {
                    if (!old.equals(f.getValue())) older.add(f.getKey());
                    continue;
                }
                Path to = folder.resolve(f.getKey());
                if (adb.pull(120, LOGS + "/" + f.getKey(), to.toString()).code != 0) throw lost(folder);
                got++;
            }
        }
        // Each push starts a new process, so its lines are only from the running code.
        Adb.Result cat = adb.shell(60, "logcat -d -v threadtime --pid=" + pid);
        if (cat.code != 0) throw lost(folder);
        Files.write(folder.resolve("logcat.txt"), cat.out.getBytes(Bytes.UTF8));
        if (!running(adb).equals(running) || !pid(adb).equals(pid)) {
            throw stop(folder, Deploy.NO_ANSWER, "UNKNOWN. The robot app restarted while the logs were fetched. Do not use them. Fetch again.", said);
        }

        String files = before != null ? got + (got == 1 ? " log file" : " log files") + " from this code, and logcat.txt"
                : "Only logcat.txt. " + (running.equals("base") ? "After a normal install K Load can't tell which other log files are new"
                : "K Load has no note of which log files are older than this push, so push again");
        if (!older.isEmpty()) files += ". Not fetched, because older code started them: " + older;
        if (!skipped.isEmpty()) files += ". Not fetched, because they are folders or have odd names: " + skipped;
        if (before != null && !before.pid.equals(pid)) files += ". The app restarted since the push, so logcat.txt lacks what came before, such as a crash";
        if (!said.contains(Status.SAME)) {
            throw stop(folder, Deploy.FAILED, "OLD CODE. These logs are not from the code on this laptop. Push, run the OpMode, and fetch again.", said);
        }
        verdict(folder, "CURRENT. When they were fetched, these logs were from the code on this laptop.\n" + said.get(0) + "\nFiles: " + files + "\n");
        return Screen.block("LOGS ARE CURRENT", "Robot", said.get(0).replaceFirst("Robot runs: ", "Runs "), "Files", files, "Folder", folder.toString(),
                "Next", before != null && got == 0 ? "No new log file yet. Run the OpMode, then fetch again" : "Use only the files in this folder");
    }

    /** What was there when this push started to run, or null if nobody noted it. */
    private static Note note(Adb adb, String running) throws IOException, InterruptedException {
        Adb.Result r = adb.shell(15, "cat " + BEFORE);
        int line = r.out.indexOf('\n');
        if (r.code != 0 || line < 0 || !r.out.startsWith(running + " ")) return null;
        Map<String, Long> files = files(new Adb.Result(0, r.out.substring(line + 1)), new ArrayList<>());
        return files == null ? null : new Note(r.out.substring(running.length() + 1, line), files);
    }

    private static final class Note {
        final String pid;
        final Map<String, Long> files;

        Note(String pid, Map<String, Long> files) {
            this.pid = pid;
            this.files = files;
        }
    }

    /** Null if the list is not complete. */
    static Map<String, Long> files(Adb.Result r, List<String> skipped) {
        if (r.code != 0 || !(r.out.equals("end\n") || r.out.endsWith("\nend\n"))) return null;
        Map<String, Long> out = new TreeMap<>();
        for (String line : r.out.split("\n")) {
            if (line.equals("end") || line.startsWith("total ")) continue;
            Matcher m = FILE.matcher(line);
            // The name becomes a file name on this laptop, so not every name will do.
            if (m.matches() && SAFE.matcher(m.group(2)).matches() && !OURS.contains(m.group(2).toLowerCase(Locale.ROOT))) out.put(m.group(2), Long.parseLong(m.group(1)));
            else skipped.add(m.matches() ? m.group(2) : line);
        }
        return out;
    }

    private static String running(Adb adb) throws IOException, InterruptedException, Deploy.Stop {
        Map<String, String> s = Deploy.fields(adb.shell(10, "cat " + Deploy.FOLDER + "/status"));
        String id = s == null ? null : s.get("running");
        if (id == null || !(id.equals("base") || Bytes.isSha256(id))) throw new Deploy.Stop(Deploy.NO_ANSWER, "UNKNOWN. The robot stopped answering.");
        return id;
    }

    private static String pid(Adb adb) throws IOException, InterruptedException, Deploy.Stop {
        String pid = adb.shell(10, "pidof " + Deploy.APP).out.trim();
        if (!pid.matches("\\d+")) throw new Deploy.Stop(Deploy.NO_ANSWER, "UNKNOWN. The robot app is not running.");
        return pid;
    }

    private static Deploy.Stop lost(Path folder) {
        return new Deploy.Stop(Deploy.NO_ANSWER, "UNKNOWN. The connection broke while the logs were fetched. Do not use " + folder);
    }

    private static Deploy.Stop stop(Path folder, int code, String what, List<String> said) throws IOException {
        verdict(folder, what + "\n" + String.join("\n", said) + "\n");
        return new Deploy.Stop(code, what + " " + String.join("\n", said) + "\nFolder: " + folder);
    }

    private static void verdict(Path folder, String text) throws IOException {
        Files.write(folder.resolve(VERDICT), text.getBytes(Bytes.UTF8));
    }
}
