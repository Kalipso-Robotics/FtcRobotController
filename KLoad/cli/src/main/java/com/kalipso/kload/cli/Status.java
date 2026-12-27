package com.kalipso.kload.cli;

import com.kalipso.kload.Bytes;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.UUID;

/**
 * Compares the code the robot runs with the source files on this laptop. It never guesses: if the
 * robot did not answer just now, or has no list of its files, it says that it can't tell.
 */
final class Status {
    static final String SAME = "UP TO DATE. The robot runs the code on this laptop.";
    /** The hub can hide a file that was just made or deleted for about 10 s. */
    int answerSeconds = 15;
    private final Adb adb;

    Status(Adb adb) {
        this.adb = adb;
    }

    /** @param mine this laptop's list, as kload.gradle writes it */
    List<String> run(String libs, String mine) throws IOException, InterruptedException, Deploy.Stop {
        adb.choose();
        String name = UUID.randomUUID().toString(), ping = Deploy.FOLDER + "/ping/";
        // Looked at before the robot answers. A push moves from inbox/ to taken/ to the status, so one that is
        // in neither folder now is in the status by the time of the answer.
        Adb.Result inbox = adb.shell(5, "ls " + Deploy.FOLDER + "/inbox"), taken = adb.shell(5, "ls " + Deploy.FOLDER + "/taken");
        if (adb.shell(10, "echo > " + ping + name).code != 0) throw unknown("K Load is not on this robot, or the robot can't be reached.");
        long end = System.nanoTime() + answerSeconds * 1_000_000_000L;
        while (true) {
            Adb.Result left = adb.shell(5, "ls " + ping);
            if (left.code == 0 && !left.out.contains(name)) break;
            if (System.nanoTime() >= end) {
                adb.shell(5, "rm -f " + ping + name);
                throw unknown("K Load did not answer. The robot app may be closed or still starting.");
            }
            Thread.sleep(200);
        }
        Map<String, String> robot = Deploy.fields(adb.shell(10, "cat " + Deploy.FOLDER + "/status"));
        if (robot == null || robot.get("running") == null || robot.get("phase") == null) throw unknown("The robot's status could not be read.");
        if (robot.get("running").equals("none") || robot.get("phase").equals("failed")) {
            return Collections.singletonList("PUSH FAILED. " + (robot.get("running").equals("none") ? "The robot runs no team code. "
                    : "The robot app is restarting. ") + robot.getOrDefault("why", ""));
        }
        boolean installed = robot.get("running").equals("base");
        List<String> out = new ArrayList<>();
        out.add("Robot runs: " + (installed ? "the last normal install" : "K Load push " + robot.get("running").substring(0, 12)
                + (robot.get("phase").equals("confirmed") ? "" : ", which is still being checked")));

        Map<String, String> here = files(mine);
        if (here == null) throw new IOException("this laptop's list of source files is damaged");
        Adb.Result r = adb.shell(10, "cat " + Deploy.FOLDER + "/sources/" + robot.get(installed ? "app" : "running"));
        Map<String, String> there = r.code == 0 ? files(r.out) : null;
        if (there == null) {
            throw unknown(out.get(0) + ". There is no list of the files in it, so they can't be compared.");
        }
        List<String> different = new ArrayList<>();
        for (Map.Entry<String, String> f : here.entrySet()) {
            String old = there.remove(f.getKey());
            if (old == null) different.add("  added    " + f.getKey());
            else if (!old.equals(f.getValue())) different.add("  changed  " + f.getKey());
        }
        for (String gone : there.keySet()) different.add("  deleted  " + gone);
        boolean sameLibs = libs.equals(robot.get("libs"));
        if (!different.isEmpty()) {
            out.add(different.size() + (different.size() == 1 ? " FILE" : " FILES") + " NOT ON THE ROBOT YET:");
            out.addAll(different);
        }
        if (!sameLibs) out.add("NEEDS A NORMAL INSTALL. Something K Load can't send is different: a library, an asset, a hardware driver or code outside the hot package.");
        // Even if the files are the same, other code may be about to start.
        if (inbox.code != 0 || taken.code != 0) throw unknown("The robot stopped answering.");
        if (!"none".equals(robot.get("pending")) || !inbox.out.trim().isEmpty() || !taken.out.trim().isEmpty()) {
            out.add("ANOTHER PUSH IS WAITING on the robot. It starts when the robot restarts.");
        } else if (different.isEmpty() && sameLibs) {
            out.add(SAME);
        }
        if (!"none".equals(robot.get("failed"))) out.add("An earlier push, " + robot.get("failed").substring(0, 12) + ", failed. The robot does not run it.");
        return out;
    }

    private static Deploy.Stop unknown(String why) {
        return new Deploy.Stop(Deploy.NO_ANSWER, "CAN'T TELL. " + why);
    }

    /** Path to hash. Null if the list is not complete. */
    static Map<String, String> files(String list) {
        if (!list.endsWith("\nend\n")) return null;
        Map<String, String> out = new TreeMap<>();
        for (String line : list.substring(0, list.length() - 4).split("\n")) {
            if (line.equals("sources 1")) continue;
            if (line.length() < 66 || line.charAt(64) != ' ' || !Bytes.isSha256(line.substring(0, 64))) return null;
            out.put(line.substring(65), line.substring(0, 64));
        }
        return out;
    }
}
