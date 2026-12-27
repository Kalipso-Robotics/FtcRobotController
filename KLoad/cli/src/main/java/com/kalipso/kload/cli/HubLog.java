package com.kalipso.kload.cli;

import com.kalipso.kload.Bytes;
import com.kalipso.kload.Journal;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Pattern;

/** Copies the robot's side of the story into this run's log. If that fails it says so and goes on. */
final class HubLog {
    private static final Pattern LINE = Pattern.compile("\\d{4}-\\d\\d-\\d\\d \\d\\d:\\d\\d:\\d\\d\\.\\d{3}Z  .*");
    private static final int MOST = 200;

    private HubLog() {
    }

    /** Returns false if the robot's log could not be read. @param all also lines that an earlier run already copied */
    static boolean pull(Adb adb, RunLog log, boolean all) {
        if (log.file() == null) return false;
        try {
            Adb.Result r = adb.shell(15, "cat " + Deploy.FOLDER + "/" + Journal.OLDER + " 2>/dev/null; echo; cat " + Deploy.FOLDER + "/" + Journal.NAME);
            List<String> lines = new ArrayList<>();
            for (String l : r.out.split("\n")) if (LINE.matcher(l).matches()) lines.add(l);
            if (r.code != 0 || lines.isEmpty()) {
                log.line("ROBOT LOG MISSING: " + (r.out.trim().isEmpty() ? "it is empty" : r.out.trim().split("\n")[0]));
                return false;
            }
            Path seen = log.file().resolveSibling(".seen");
            String last = Bytes.sha256(lines.get(lines.size() - 1).getBytes(Bytes.UTF8));
            int from = 0;
            if (!all && Files.exists(seen)) {
                String before = new String(Files.readAllBytes(seen), Bytes.UTF8).trim();
                // Not found means another robot, or it was so long ago that the line is gone.
                for (int i = 0; i < lines.size(); i++) {
                    if (Bytes.sha256(lines.get(i).getBytes(Bytes.UTF8)).equals(before)) from = i + 1;
                }
            }
            log.line("--- robot log, " + (lines.size() - from) + (all ? "" : " new") + " lines, robot clock in UTC ---");
            for (String l : lines.subList(from, lines.size())) log.line("  | " + l);
            if (!all) Files.write(seen, last.getBytes(Bytes.UTF8));

            Adb.Result clock = adb.shell(5, "date +%s");
            if (clock.out.trim().matches("\\d{9,11}")) {
                log.line("robot clock minus laptop clock: " + (Long.parseLong(clock.out.trim()) - System.currentTimeMillis() / 1000) + " s");
            }
            Adb.Result cat = adb.shell(15, "logcat -d -v threadtime -s KLoad:V AndroidRuntime:E");
            if (cat.code != 0) {
                log.line("ROBOT LOGCAT MISSING: " + cat.out.trim().split("\n")[0]);
                return true;
            }
            List<String> ours = ours(cat.out);
            log.line("--- robot logcat, last " + ours.size() + " K Load lines ---");
            for (String l : ours) log.line("  | " + l);
            return true;
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } catch (Exception e) {
            log.line("ROBOT LOG MISSING: " + e.getMessage());
        }
        return false;
    }

    /** K Load's own lines, and crashes of the robot app or that mention K Load. Nobody else's. */
    static List<String> ours(String logcat) {
        List<String> out = new ArrayList<>();
        List<String> crash = new ArrayList<>();
        for (String l : (logcat + "\nend").split("\n")) {
            boolean crashLine = l.contains(" AndroidRuntime: ");
            // Each crash starts with this line, and other lines may come in between.
            if (!crashLine && !l.equals("end")) {
                if (l.contains(" KLoad   : ") || l.contains(" KLoad: ")) out.add(l);
                continue;
            }
            if (l.equals("end") || l.contains("FATAL EXCEPTION")) {
                if (crash.stream().anyMatch(c -> c.contains("Process: " + Deploy.APP) || c.toLowerCase().matches(".*k ?load.*"))) out.addAll(crash);
                crash.clear();
            }
            if (crashLine) crash.add(l);
        }
        return out.size() <= MOST ? out : out.subList(out.size() - MOST, out.size());
    }
}
