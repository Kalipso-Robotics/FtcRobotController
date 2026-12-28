package com.kalipso.kload.cli;

import com.kalipso.kload.Bytes;
import com.kalipso.kload.Engine;
import com.kalipso.kload.Keys;
import java.io.File;
import java.io.IOException;
import java.nio.file.AccessDeniedException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.security.GeneralSecurityException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.FutureTask;
import java.util.regex.Pattern;

/** The kload command. */
public final class Main {
    private static final String HELP = "kload setup --list <assets/kload.keys> [--name <laptop>] [--key <file>]\n"
            + "    Makes this laptop's key if it has none, and adds the public half to the list\n"
            + "kload libs <build options> --out <file> [--keys <file>] [--sources <list>] [--items <folder>]\n"
            + "    Writes the fingerprint of everything a hot load can't change\n"
            + "kload deploy <build options> --d8 <jar> --android <jars> --classpath <jars> --cache <folder> [--sources <list>] [--note <text>] [--adb <path>] [--serial <id>] [--key <file>] [--wait <seconds>] [--confirm true] [--items <folder>]\n"
            + "    Packs and sends the code, and waits until the robot says it is running. An OpMode that runs is stopped first.\n"
            + "    --confirm true also waits until the robot has watched it for 10 s\n"
            + "kload status <build options> --sources <list> [--adb <path>] [--serial <id>]\n"
            + "    Says which source files on this laptop are not in the code the robot runs\n"
            + "kload freshlogs <build options> --sources <list> --into <folder> [--adb <path>] [--serial <id>]\n"
            + "    Fetches only the team's logs that the running code wrote, and fails if that is not this laptop's code\n"
            + "kload log [--adb <path>] [--serial <id>]\n"
            + "    Fetches the robot's log without sending code\n"
            + "\ndeploy, status, freshlogs and log write a log file. --log <file> says where, otherwise it goes in ~/.kload/logs\n"
            + "Build options: --hot <package> --classes <folders> --fixed <jars and folders>\n"
            + "Lists are separated by " + File.pathSeparator + ". @file reads options from a file, one per line.\n"
            + "\nExit codes: 0 running, 1 refused or failed, 2 wrong usage, 3 on the robot and waiting when it last answered, so it may start at any time, 4 no clear answer";

    static final String VERSION = "0.1.0";

    private Main() {
    }

    public static void main(String[] args) {
        System.exit(run(args));
    }

    static int run(String[] args) {
        try {
            if (args.length > 1 && args[0].equals("setup")) return setup(options(args, "list", "name", "key"));
            if (args.length > 1 && args[0].equals("libs")) return libs(options(args, "hot", "classes", "fixed", "out", "keys", "sources", "items"));
            if (args.length > 1 && args[0].equals("deploy")) {
                return deploy(options(args, "hot", "classes", "fixed", "d8", "android", "classpath", "cache", "sources", "note", "adb", "serial", "key", "wait", "confirm", "items", "log"));
            }
            if (args.length > 1 && args[0].equals("status")) return status(options(args, "hot", "classes", "fixed", "sources", "adb", "serial", "log"));
            if (args.length > 1 && args[0].equals("freshlogs")) return freshLogs(options(args, "hot", "classes", "fixed", "sources", "into", "adb", "serial", "log"));
            if (args.length > 0 && args[0].equals("log")) return log(options(args, "adb", "serial", "log"));
            System.err.println(HELP);
            return 2;
        } catch (Deploy.Stop e) {
            System.err.println(e.getMessage());
            return e.code;
        } catch (IllegalArgumentException e) {
            System.err.println(e.getMessage() + "\n\n" + HELP);
            return 2;
        } catch (Exception e) {
            System.err.println("kload: " + (e instanceof AccessDeniedException ? "no permission for " : "") + e.getMessage());
            return 1;
        }
    }

    private static int setup(Map<String, String> o) throws Exception {
        Path key = o.containsKey("key") ? Path.of(o.get("key")) : KeyFile.standard();
        if (Setup.run(key, Path.of(need(o, "list")), o.get("name"))) {
            System.err.println("K Load: added this laptop to kload.keys. Commit that file. The robot trusts this laptop after a normal install from it.");
        }
        return 0;
    }

    private static int libs(Map<String, String> o) throws Exception {
        if (o.containsKey("keys")) {
            // The robot would turn K Load off for a bad file. Better to hear it before the install.
            try {
                if (Keys.parse(new String(Files.readAllBytes(Path.of(o.get("keys"))), Bytes.UTF8)).isEmpty()) {
                    throw new GeneralSecurityException("it has no keys. Run: gradlew kloadSetup");
                }
            } catch (GeneralSecurityException e) {
                throw new IllegalStateException("kload.keys is not usable: " + e.getMessage() + ". Each line needs its own laptop name");
            }
        }
        Path out = Path.of(need(o, "out"));
        Files.createDirectories(out.toAbsolutePath().getParent());
        // For the installed app. A push has its own list.
        if (o.containsKey("sources")) Files.copy(Path.of(o.get("sources")), out.resolveSibling("kload.sources"), StandardCopyOption.REPLACE_EXISTING);
        String print = fingerprint(o);
        if (o.containsKey("items")) {
            // Named by the fingerprint, so a later push finds the list of exactly the install that the robot has.
            Path items = Path.of(o.get("items"));
            Files.createDirectories(items);
            Files.write(items.resolve(print), Pack.items(paths(o, "fixed"), paths(o, "classes"), need(o, "hot")));
        }
        try {
            Pack.checkOutside(paths(o, "classes"), need(o, "hot"));
        } catch (IOException e) {
            System.err.println("K Load: this install is fine, but no push will work after it. " + e.getMessage());
        }
        Files.write(out, (print + "\n" + need(o, "hot") + "\n"
                + String.join("\n", Pack.installedClasses(paths(o, "classes"), need(o, "hot"))) + "\n").getBytes(Bytes.UTF8));
        return 0;
    }

    /** A run that is written down: how it started, what the robot said, and how it ended, Ctrl-C included. */
    private interface Logged {
        String run(RunLog log, Adb adb) throws Exception;
    }

    private static int logged(Map<String, String> o, boolean fetch, Logged what) throws Exception {
        // Gradle starts the file itself, because compiling comes first.
        RunLog log = o.containsKey("log") ? RunLog.on(Path.of(o.get("log"))) : RunLog.in(Path.of(System.getProperty("user.home"), ".kload", "logs"));
        Thread stopped = new Thread(() -> log.end("stopped before it finished"));
        Runtime.getRuntime().addShutdownHook(stopped);
        Adb adb = new Adb(o.getOrDefault("adb", "adb"), o.get("serial"));
        try {
            log.line("K Load " + VERSION + ", Java " + System.getProperty("java.version") + ", " + System.getProperty("os.name") + " "
                    + System.getProperty("os.version") + " " + System.getProperty("os.arch"));
            String result = null;
            try {
                log.line(adb.version());
                adb.logTo(log);
                result = what.run(log, adb);
            } catch (Exception e) {
                result = (e instanceof Deploy.Stop ? "exit " + ((Deploy.Stop) e).code : "exit 1") + ". " + e.getMessage();
                throw e;
            } finally {
                adb.endRepeats();
                adb.logTo(RunLog.off());
                if (fetch && adb.hasRobot()) HubLog.pull(adb, log, false);
                else if (fetch) log.line("ROBOT LOG MISSING: no robot was connected");
                log.end(result == null ? "K Load itself crashed" : result);
            }
            return 0;
        } finally {
            Runtime.getRuntime().removeShutdownHook(stopped);
            if (!o.containsKey("log") && log.file() != null) System.err.println("kload: log of this run: " + log.file());
        }
    }

    private static int log(Map<String, String> o) throws Exception {
        return logged(o, false, (log, adb) -> {
            adb.choose();
            if (!HubLog.pull(adb, log, true)) throw new Deploy.Stop(Deploy.NO_ANSWER, "The robot's log could not be read. The log of this run says why.");
            return "fetched the robot's log";
        });
    }

    private static int status(Map<String, String> o) throws Exception {
        return logged(o, false, (log, adb) -> {
            List<String> said = new Status(adb).run(fingerprint(o), new String(Files.readAllBytes(Path.of(need(o, "sources"))), Bytes.UTF8));
            for (String line : said) {
                log.line(line);
                System.out.println(line);
            }
            return "told the difference";
        });
    }

    private static int freshLogs(Map<String, String> o) throws Exception {
        try {
            return logged(o, false, (log, adb) -> {
                System.out.println(Fresh.fetch(adb, new Status(adb), fingerprint(o), new String(Files.readAllBytes(Path.of(need(o, "sources"))), Bytes.UTF8), Path.of(need(o, "into"))));
                return "fetched the logs of the running code";
            });
        } catch (Deploy.Stop e) {
            System.out.println(Screen.badLogs(e.code, e.getMessage()));
            return e.code;
        }
    }

    private static int deploy(Map<String, String> o) throws Exception {
        try {
            return logged(o, true, (log, adb) -> deploy(o, log, adb));
        } catch (IllegalArgumentException e) {
            throw e; // Wrong usage.
        } catch (Exception e) {
            int code = e instanceof Deploy.Stop ? ((Deploy.Stop) e).code : Deploy.FAILED;
            System.out.println(Screen.failed(code, (e instanceof AccessDeniedException ? "no permission for " : "") + e.getMessage(),
                    e instanceof Deploy.Stop ? ((Deploy.Stop) e).stopped : null));
            return code;
        }
    }

    private static String deploy(Map<String, String> o, RunLog log, Adb adb) throws Exception {
        long began = System.nanoTime(), step = log.start("compare with the installed app");
        long[] packed = new long[1];
        Pack.checkOutside(paths(o, "classes"), need(o, "hot"));
        // Packed while the robot is asked. If the answer is no, it is waited for and thrown away, so that the next push can reuse it.
        FutureTask<byte[]> pack = new FutureTask<>(() -> {
            long start = System.nanoTime();
            byte[] code = Pack.dex(Path.of(need(o, "d8")), paths(o, "android"), paths(o, "classpath"), paths(o, "classes"),
                    need(o, "hot"), Path.of(need(o, "cache")));
            packed[0] = System.nanoTime() - start;
            return code;
        });
        new Thread(pack, "pack").start();
        try {
            return deploy(o, log, adb, pack, packed, began, step);
        } finally {
            try {
                pack.get();
            } catch (ExecutionException e) {
                // Whoever needed the code has said so.
            }
        }
    }

    private static String deploy(Map<String, String> o, RunLog log, Adb adb, FutureTask<byte[]> pack, long[] packed, long began, long step) throws Exception {
        String libs = fingerprint(o);
        log.done("compare with the installed app", step, "libraries " + libs);
        Deploy d = new Deploy(adb, s -> {
            String line = Screen.step(s);
            if (line != null) System.out.println(line);
        });
        d.logTo(log);
        d.confirm = Boolean.parseBoolean(o.get("confirm"));
        Deploy.Changes inGeneral = d.changes;
        d.changes = old -> {
            Path then = Path.of(o.getOrDefault("items", "")).resolve(old);
            // Only this laptop's own builds are there. If another one did the install, nobody here knows.
            if (!o.containsKey("items") || !Bytes.isSha256(old) || !Files.isRegularFile(then)) return inGeneral.since(old);
            return Pack.difference(Files.readAllLines(then), Pack.items(paths(o, "fixed"), paths(o, "classes"), need(o, "hot")));
        };
        if (o.containsKey("wait")) d.answerSeconds = Integer.parseInt(o.get("wait"));
        Path key = o.containsKey("key") ? Path.of(o.get("key")) : KeyFile.standard();
        String id = d.run(libs, o.getOrDefault("note", ""), () -> {
            long start = log.start("wait for the packed code");
            byte[] code;
            try {
                code = pack.get();
            } catch (ExecutionException e) {
                if (e.getCause() instanceof IOException) throw (IOException) e.getCause();
                if (e.getCause() instanceof RuntimeException) throw (RuntimeException) e.getCause();
                throw new IOException(e.getCause());
            }
            log.done("wait for the packed code", start, "changed classes: " + Pack.lastDexed + ", " + code.length + " bytes, packed in " + packed[0] / 1_000_000 + " ms");
            System.out.printf("[1/4] Packed your code in %.1f s%n", packed[0] / 1e9);
            Map<String, byte[]> files = new HashMap<>();
            files.put("code.jar", code);
            if (o.containsKey("sources")) files.put(Engine.SOURCES, Files.readAllBytes(Path.of(o.get("sources"))));
            return files;
        }, KeyFile.read(key));
        // The push has worked by now. So trouble here only costs the fresh logs.
        try {
            if (!Fresh.remember(adb, id)) log.line("could not note which logs are older than this push");
        } catch (IOException | Deploy.Stop e) {
            log.line("could not note which logs are older than this push: " + e.getMessage());
        }
        long seconds = (System.nanoTime() - began) / 1_000_000_000L;
        System.out.println(d.confirmed ? Screen.success(id, d.stopped, seconds) : Screen.started(id, d.stopped, seconds));
        return "exit 0. Running on the robot" + (d.confirmed ? "" : ", which still watches it") + ": " + id;
    }

    private static String fingerprint(Map<String, String> o) throws Exception {
        return Pack.fingerprint(paths(o, "fixed"), paths(o, "classes"), need(o, "hot"));
    }

    private static Map<String, String> options(String[] args, String... known) throws Exception {
        List<String> all = new ArrayList<>();
        for (String a : Arrays.asList(args).subList(1, args.length)) {
            // Long classpaths don't fit on a Windows command line.
            if (a.startsWith("@")) all.addAll(Files.readAllLines(Path.of(a.substring(1))));
            else all.add(a);
        }
        Map<String, String> out = new HashMap<>();
        for (int i = 0; i < all.size(); i += 2) {
            String name = all.get(i);
            if (!name.startsWith("--") || !Arrays.asList(known).contains(name.substring(2))) {
                throw new IllegalArgumentException("unknown option " + name);
            }
            if (i + 1 == all.size()) throw new IllegalArgumentException(name + " needs a value");
            out.put(name.substring(2), all.get(i + 1));
        }
        return out;
    }

    private static String need(Map<String, String> o, String name) {
        String v = o.get(name);
        if (v == null || v.isEmpty()) throw new IllegalArgumentException("--" + name + " is missing");
        return v;
    }

    private static List<Path> paths(Map<String, String> o, String name) {
        List<Path> out = new ArrayList<>();
        for (String p : need(o, name).split(Pattern.quote(File.pathSeparator))) if (!p.isEmpty()) out.add(Path.of(p));
        return out;
    }
}
