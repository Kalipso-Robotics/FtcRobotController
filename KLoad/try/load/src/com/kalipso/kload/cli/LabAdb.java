package com.kalipso.kload.cli;

import java.io.*;
import java.nio.file.*;

/** Stands in for adb. Copies files into the pretend robot's folder, slowly, and fails when its Wi-Fi or power is off. */
public final class LabAdb {
    public static void main(String[] a) throws Exception {
        Path robot = Path.of(a[0]);
        int i = 1;
        if (a[i].equals("devices")) {
            System.out.println("List of devices attached" + (off(robot) ? "" : "\npretend-robot\tdevice"));
            return;
        }
        if (a[i].equals("version")) { System.out.println("Pretend adb of K Load's test page"); return; }
        if (a[i].equals("-s")) i += 2;
        if (off(robot)) gone();
        if (a[i].equals("push")) push(robot, Path.of(a[i + 1]), here(robot, a[i + 2]));
        else shell(robot, a[i + 1]);
    }

    private static boolean off(Path robot) { return Files.exists(robot.resolve("wifi-off")) || Files.exists(robot.resolve("power-off")); }
    private static void gone() { System.out.println("error: device offline"); System.exit(1); }

    /** Only paths inside K Load's folder. */
    private static Path here(Path robot, String p) {
        Path shared = robot.resolve("shared").toAbsolutePath().normalize(), f = shared.resolve(p.replace(Deploy.FOLDER + "/", "")).normalize();
        if (!p.startsWith(Deploy.FOLDER + "/") || !f.startsWith(shared)) throw new IllegalArgumentException("outside the robot folder: " + p);
        return f;
    }

    private static void push(Path robot, Path from, Path to) throws Exception {
        byte[] b = Files.readAllBytes(from);
        try (OutputStream out = Files.newOutputStream(to)) {
            for (int n = 0, step = Math.max(1, b.length / 24); n < b.length; n += step) {
                if (off(robot)) { out.close(); gone(); }
                out.write(b, n, Math.min(step, b.length - n));
                Thread.sleep(80);
            }
        }
        System.out.println("1 file pushed");
    }

    /** The handful of commands K Load sends. */
    private static void shell(Path robot, String c) throws IOException {
        String[] w = c.split(" ");
        try {
            switch (w[0]) {
                case "cat": System.out.write(Files.readAllBytes(here(robot, w[1]))); System.out.flush(); return;
                case "mv": Files.move(here(robot, w[1]), here(robot, w[2]), StandardCopyOption.ATOMIC_MOVE); System.out.println("moved"); return;
                case "rm": if (w[1].equals("-f")) Files.deleteIfExists(here(robot, w[2])); else { Files.delete(here(robot, w[1])); System.out.println("removed"); } return;
                default: return;
            }
        } catch (NoSuchFileException e) {
            System.out.println("No such file or directory");
            if (w[0].equals("mv")) System.out.println("kept");
            else System.exit(1);
        }
    }
}
