package com.kalipso.kload.cli;

import com.kalipso.kload.Bytes;
import com.kalipso.kload.HotNames;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.security.MessageDigest;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collection;
import java.util.Collections;
import java.util.Deque;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.TreeSet;
import java.util.concurrent.TimeUnit;
import java.util.regex.Pattern;
import java.util.stream.Collectors;
import java.util.stream.Stream;
import java.util.zip.ZipEntry;
import java.util.zip.ZipException;
import java.util.zip.ZipFile;

/** Turns compiled classes into a dex jar, and libraries into a fingerprint. */
public final class Pack {
    /** What a class file holds if the SDK takes the class from the installed app. */
    private static final String[] FROM_THE_APP = {"Lcom/qualcomm/robotcore/hardware/configuration/annotations/",
        "Lcom/qualcomm/robotcore/hardware/configuration/I2cSensor;", "Lcom/qualcomm/robotcore/hardware/configuration/MotorType;",
        "Lorg/firstinspires/ftc/ftccommon/external/On", "Lorg/firstinspires/ftc/ftccommon/external/WebHandlerRegistrar;",
        "Lcom/qualcomm/robotcore/eventloop/opmode/OpModeRegistrar;", "Lorg/firstinspires/ftc/robotcore/external/Export"};

    /** How many classes the last pack could not reuse. For the tests. */
    static int lastDexed;
    private static final Pattern BUILD_TIME = Pattern.compile("\\d{4}-\\d\\d-\\d\\dT\\d\\d:\\d\\d:\\d\\d\\.\\d{3}[+-]\\d{4}");

    private Pack() {
    }

    /**
     * One hash over the content of every library, in any order. Where a library is on the disk and when
     * it was packed don't count, so two laptops with the same libraries get the same answer.
     */
    public static String fingerprint(Collection<Path> libraries) throws IOException {
        TreeSet<String> all = new TreeSet<>();
        for (Path p : libraries) {
            if (!Files.exists(p)) continue;
            if (Files.isRegularFile(p)) {
                all.add(p.toString().endsWith(".jar") ? jar(p) : Bytes.sha256(Files.readAllBytes(p)));
                continue;
            }
            TreeMap<String, String> inside = new TreeMap<>();
            for (Path f : filesIn(p)) {
                String name = p.relativize(f).toString().replace('\\', '/');
                // The robot only believes the list inside its installed app. So a teammate's new line
                // needs no full install on every other laptop.
                if (name.equals("kload.keys") || name.equals(".gitattributes")) continue;
                inside.put(name, Bytes.sha256(Files.readAllBytes(f)));
            }
            all.add(Bytes.sha256(inside.toString().getBytes(Bytes.UTF8)));
        }
        MessageDigest d = Bytes.newSha256();
        for (String s : all) d.update(s.getBytes(Bytes.UTF8));
        return Bytes.hex(d.digest());
    }

    // The local dex cache can miss when a tool jar is repacked. Hash its bytes without
    // unpacking every class. The installed app fingerprint still compares jar contents.
    private static String toolHash(Path p) throws IOException {
        if (Files.isDirectory(p)) return fingerprint(Collections.singleton(p));
        MessageDigest d = Bytes.newSha256();
        try (InputStream in = Files.newInputStream(p)) {
            byte[] buffer = new byte[65536];
            for (int n; (n = in.read(buffer)) != -1;) d.update(buffer, 0, n);
        }
        return Bytes.hex(d.digest());
    }

    private static String jar(Path p) throws IOException {
        TreeMap<String, String> inside = new TreeMap<>();
        try (ZipFile z = new ZipFile(p.toFile())) {
            for (ZipEntry e : Collections.list(z.entries())) {
                if (e.isDirectory()) continue;
                try (InputStream in = z.getInputStream(e)) {
                    inside.put(e.getName(), content(e.getName(), in.readAllBytes()));
                }
            }
        } catch (ZipException e) {
            // Not a real jar. Its bytes still tell us whether it changed.
            return Bytes.sha256(Files.readAllBytes(p));
        }
        return Bytes.sha256(inside.toString().getBytes(Bytes.UTF8));
    }

    /**
     * The FTC SDK writes the build time into two of its classes, so without this no two builds would
     * match. Nothing else about a class is ignored.
     */
    private static String content(String name, byte[] data) {
        if (!name.endsWith(".class")) return Bytes.sha256(data);
        String text = new String(data, StandardCharsets.ISO_8859_1);
        return Bytes.sha256(BUILD_TIME.matcher(text).replaceAll("time").getBytes(StandardCharsets.ISO_8859_1));
    }

    /**
     * The fingerprint of everything a hot load can't replace: libraries, asset folders, and the
     * compiled classes that stay as installed. If any of it changes, the team needs a full install.
     */
    public static String fingerprint(Collection<Path> libraries, Collection<Path> classDirs, String hotPackage) throws IOException {
        new HotNames(hotPackage); // Refuses a package that would reach the SDK or K Dash.
        TreeMap<String, String> kept = new TreeMap<>();
        kept.put("hot package", hotPackage);
        kept.put("libraries", fingerprint(libraries));
        Map<String, byte[]> hot = new TreeMap<>();
        for (Map.Entry<String, byte[]> f : compiled(classDirs).entrySet()) {
            // Kotlin's list of files with top-level code. Only the compiler reads it.
            if (f.getKey().endsWith(".kotlin_module")) continue;
            if (!f.getKey().startsWith(hotPackage.replace('.', '/') + "/")) kept.put(f.getKey(), content(f.getKey(), f.getValue()));
            else if (f.getKey().endsWith(".class")) hot.put(f.getKey(), f.getValue());
        }
        Set<String> stay = stay(hot);
        for (Map.Entry<String, byte[]> c : hot.entrySet()) {
            if (stay.contains(outer(c.getKey()))) kept.put(c.getKey(), Bytes.sha256(c.getValue()));
        }
        return Bytes.sha256(kept.toString().getBytes(Bytes.UTF8));
    }

    /** Names of the team's classes that stay as installed. The robot must use the same list, so it is in the app. */
    static Set<String> installedClasses(Collection<Path> classDirs, String hotPackage) throws IOException {
        Map<String, byte[]> hot = compiled(classDirs);
        hot.keySet().removeIf(name -> !name.startsWith(hotPackage.replace('.', '/') + "/") || !name.endsWith(".class"));
        Set<String> out = new TreeSet<>();
        for (String c : stay(hot)) out.add(c.replace('/', '.'));
        return out;
    }

    private static Map<String, byte[]> compiled(Collection<Path> classDirs) throws IOException {
        Map<String, byte[]> out = new TreeMap<>();
        for (Path dir : classDirs) {
            if (!Files.isDirectory(dir)) continue;
            for (Path f : filesIn(dir)) out.put(dir.relativize(f).toString().replace('\\', '/'), Files.readAllBytes(f));
        }
        return out;
    }

    /**
     * The SDK takes some classes from the installed app by their annotations: hardware drivers, and
     * methods it calls when the app starts. Those run as installed, and so does every team class they
     * use. With a second, newer copy of one of them the robot would run old and new code side by side.
     * Also a class that needs to be in the same package as one of them: Android counts only classes
     * that were loaded together as one package, and would stop the OpMode with an error.
     */
    private static Set<String> stay(Map<String, byte[]> hot) throws IOException {
        Map<String, String> texts = new TreeMap<>();
        Map<String, ClassFile> all = new HashMap<>();
        for (Map.Entry<String, byte[]> c : hot.entrySet()) {
            texts.merge(outer(c.getKey()), new String(c.getValue(), StandardCharsets.ISO_8859_1), (a, b) -> a + "\n" + b);
            ClassFile f = new ClassFile(c.getValue());
            all.put(f.name, f);
        }
        Set<String> out = new TreeSet<>();
        Deque<String> todo = new ArrayDeque<>();
        for (Map.Entry<String, String> c : texts.entrySet()) {
            for (String mark : FROM_THE_APP) if (c.getValue().contains(mark) && out.add(c.getKey())) todo.add(c.getKey());
        }
        while (!todo.isEmpty()) {
            while (!todo.isEmpty()) {
                String text = texts.get(todo.remove());
                for (String other : texts.keySet()) {
                    // With dots: a name for Class.forName.
                    if (!out.contains(other) && (names(text, other) || names(text, other.replace('/', '.')))) {
                        out.add(other);
                        todo.add(other);
                    }
                }
            }
            for (ClassFile c : all.values()) {
                if (!out.contains(outer(c.name)) && needsPackage(c, all, out)) {
                    out.add(outer(c.name));
                    todo.add(outer(c.name));
                }
            }
        }
        return out;
    }

    /** True if Java lets {@code c} do something with an installed class only because they share a package. */
    private static boolean needsPackage(ClassFile c, Map<String, ClassFile> all, Set<String> installed) {
        for (String[] use : c.uses) {
            ClassFile at = all.get(use[0]);
            if (at != null && installed.contains(outer(at.name)) && (at.access & ClassFile.PUBLIC) == 0) return true;
            if (use[1] == null) continue;
            while (at != null && !at.members.containsKey(use[1])) at = all.get(at.parent);
            if (at == null || !installed.contains(outer(at.name))) continue;
            int access = at.members.get(use[1]);
            if ((access & ClassFile.PUBLIC) != 0) continue;
            boolean child = false;
            for (ClassFile up = c; up != null; up = all.get(up.parent)) child |= up == at;
            if ((access & ClassFile.PROTECTED) == 0 || !child) return true;
        }
        // Replacing a method without "public" or "protected" only works inside the package. Elsewhere the old one runs.
        for (Map.Entry<String, Integer> m : c.members.entrySet()) {
            if (!m.getKey().contains("(") || m.getKey().startsWith("<") || (m.getValue() & (ClassFile.PRIVATE | ClassFile.STATIC)) != 0) continue;
            for (ClassFile up = all.get(c.parent); up != null; up = all.get(up.parent)) {
                Integer access = up.members.get(m.getKey());
                if (access != null && installed.contains(outer(up.name))
                        && (access & (ClassFile.PUBLIC | ClassFile.PROTECTED | ClassFile.PRIVATE | ClassFile.STATIC)) == 0) return true;
            }
        }
        return false;
    }

    /** True if the class file names this class, and not only one whose name begins the same. */
    private static boolean names(String text, String name) {
        name = new String(name.getBytes(Bytes.UTF8), StandardCharsets.ISO_8859_1);
        for (int at = text.indexOf(name); at >= 0; at = text.indexOf(name, at + 1)) {
            int end = at + name.length();
            char next = end == text.length() ? ';' : text.charAt(end);
            if (!(next >= 'a' && next <= 'z' || next >= 'A' && next <= 'Z' || next >= '0' && next <= '9' || next == '_' || next > 127)) return true;
        }
        return false;
    }

    /** a/B$C.class and a/B$C are part of a/B. */
    private static String outer(String file) {
        return file.replaceAll("(\\.class|\\$.*)$", "");
    }

    /**
     * Dexes the hot classes. Dex of classes that did not change is reused from {@code cache}, which
     * makes a small edit about twice as fast. Anything else that could change the result starts it over.
     */
    public static byte[] dex(Path d8Jar, Collection<Path> android, Collection<Path> classpath, Collection<Path> classDirs,
            String hotPackage, Path cache) throws IOException, InterruptedException {
        String prefix = hotPackage.replace('.', '/') + "/";
        TreeMap<String, Path> classes = new TreeMap<>();
        for (Path dir : classDirs) {
            if (!Files.isDirectory(dir)) continue;
            for (Path f : filesIn(dir)) {
                String name = dir.relativize(f).toString().replace('\\', '/');
                if (name.startsWith(prefix) && name.endsWith(".class")) classes.put(name, f);
            }
        }
        List<String> common = new ArrayList<>(Arrays.asList("--min-api", "24"));
        for (Path p : android) common.addAll(Arrays.asList("--lib", p.toString()));
        List<String> forDex = new ArrayList<>(common);
        for (Path p : classpath) if (Files.exists(p)) forDex.addAll(Arrays.asList("--classpath", p.toString()));

        // D8 gets these bytes, not the files, because the IDE can compile again while it starts.
        Map<String, byte[]> read = new HashMap<>();
        for (Map.Entry<String, Path> c : classes.entrySet()) read.put(c.getKey(), Files.readAllBytes(c.getValue()));
        // Left out, so D8 can't put a helper that other classes need into a class the robot takes from the app.
        Set<String> stay = stay(read);
        Map<String, byte[]> installed = new TreeMap<>(read);
        installed.keySet().removeIf(name -> !stay.contains(outer(name)));
        read.keySet().removeAll(installed.keySet());
        if (read.isEmpty()) throw new IOException("no compiled classes in " + hotPackage + " that K Load can send");
        Map<String, String> now = new TreeMap<>();
        boolean java8 = true;
        for (Map.Entry<String, byte[]> c : read.entrySet()) {
            byte[] data = c.getValue();
            now.put(c.getKey(), Bytes.sha256(data));
            // From Java 11 on, the dex of one class can depend on its neighbours. Don't reuse any then.
            java8 &= data.length > 7 && data[7] <= 52;
        }
        StringBuilder tools = new StringBuilder("d8 ").append(toolHash(d8Jar));
        for (Path p : android) tools.append(" lib ").append(toolHash(p));
        // AGP puts the team's own Kotlin output on the classpath. It changes with every edit, so it must
        // not count here, or nothing would ever be reused.
        for (Path p : classpath) {
            if (!classDirs.contains(p) && Files.exists(p)) tools.append(" cp ").append(fingerprint(Collections.singleton(p)));
        }
        for (Map.Entry<String, byte[]> c : installed.entrySet()) tools.append(" installed ").append(c.getKey()).append(' ').append(Bytes.sha256(c.getValue()));
        String setup = "setup " + Bytes.sha256(tools.toString().getBytes(Bytes.UTF8));
        Path index = cache.resolve("index");
        Map<String, String> old = new HashMap<>();
        if (java8 && Files.exists(index)) {
            // A power cut can leave half a list. What can't be read is done again.
            String[] lines = new String(Files.readAllBytes(index), Bytes.UTF8).split("\n");
            if (lines[0].equals(setup)) {
                for (String l : lines) if (l.length() > 65) old.put(l.substring(65), l.substring(0, 64));
            }
        }
        // Gone until every file is in place, so a stopped run can't leave a wrong cache.
        Files.deleteIfExists(index);
        Files.createDirectories(cache);
        dropOldRuns(cache);
        // D8 goes on after K Load is stopped. In a folder of its own it can't touch what a later run sends.
        Path work = Files.createTempDirectory(cache, "run-");
        try {
            List<String> changed = new ArrayList<>();
            List<String> merge = new ArrayList<>();
            for (Map.Entry<String, String> c : now.entrySet()) {
                String dex = c.getKey().replaceAll("class$", "dex");
                merge.add(cache.resolve(dex).toString());
                if (c.getValue().equals(old.get(c.getKey())) && Files.exists(cache.resolve(dex))) continue;
                Files.deleteIfExists(cache.resolve(dex));
                Path copy = work.resolve("in").resolve(c.getKey());
                Files.createDirectories(copy.getParent());
                Files.write(copy, read.get(c.getKey()));
                changed.add(dex);
            }
            lastDexed = changed.size();
            if (!changed.isEmpty()) {
                Path made = Files.createDirectories(work.resolve("out"));
                List<String> args = new ArrayList<>(Arrays.asList("--intermediate", "--file-per-class-file", "--output", made.toString()));
                Path stays = Files.createDirectories(work.resolve("installed"));
                for (Map.Entry<String, byte[]> c : installed.entrySet()) {
                    Files.createDirectories(stays.resolve(c.getKey()).getParent());
                    Files.write(stays.resolve(c.getKey()), c.getValue());
                }
                args.addAll(Arrays.asList("--classpath", stays.toString()));
                args.addAll(forDex);
                for (String dex : changed) args.add(work.resolve("in").resolve(dex.replaceAll("dex$", "class")).toString());
                d8(d8Jar, args, work);
                for (String dex : changed) {
                    if (!Files.exists(made.resolve(dex))) throw new IOException("D8 did not write " + dex);
                    Files.createDirectories(cache.resolve(dex).getParent());
                    Files.move(made.resolve(dex), cache.resolve(dex), StandardCopyOption.REPLACE_EXISTING);
                }
            }

            Path out = work.resolve("code.jar");
            List<String> args = new ArrayList<>(Arrays.asList("--output", out.toString()));
            args.addAll(common);
            args.addAll(merge);
            d8(d8Jar, args, work);
            StringBuilder text = new StringBuilder(setup).append('\n');
            for (Map.Entry<String, String> c : now.entrySet()) text.append(c.getValue()).append(' ').append(c.getKey()).append('\n');
            Files.write(index, text.toString().getBytes(Bytes.UTF8));
            return Files.readAllBytes(out);
        } finally {
            delete(work);
        }
    }

    /** Folders of runs that were stopped. No D8 is waited for longer than two minutes, so after an hour nobody needs them. */
    private static void dropOldRuns(Path cache) throws IOException {
        List<Path> runs;
        try (Stream<Path> s = Files.list(cache)) {
            runs = s.filter(p -> p.getFileName().toString().startsWith("run-")).collect(Collectors.toList());
        }
        for (Path p : runs) if (System.currentTimeMillis() - p.toFile().lastModified() > 3_600_000) delete(p);
    }

    /** What can't be deleted stays for {@link #dropOldRuns}. It never stops a send. */
    private static void delete(Path dir) {
        try (Stream<Path> s = Files.walk(dir)) {
            s.sorted(Collections.reverseOrder()).forEach(p -> p.toFile().delete());
        } catch (IOException | UncheckedIOException e) {
            // Something still writes in it.
        }
    }

    private static void d8(Path jar, List<String> args, Path work) throws IOException, InterruptedException {
        // A file, because Windows limits how long a command line can be. One argument per line.
        Path argFile = work.resolve("args");
        Files.write(argFile, args);
        Path log = work.resolve("log");
        String java = System.getProperty("java.home") + File.separator + "bin" + File.separator + "java";
        // The two -XX options trade peak speed for a quick start. Measured: 5 s instead of 13 s for 605 classes.
        Process p = new ProcessBuilder(java, "-XX:TieredStopAtLevel=1", "-XX:+UseSerialGC", "-cp", jar.toString(),
                "com.android.tools.r8.D8", "@" + argFile).redirectErrorStream(true).redirectOutput(log.toFile()).start();
        if (!p.waitFor(120, TimeUnit.SECONDS)) {
            p.destroyForcibly();
            throw new IOException("D8 did not finish in 120 s");
        }
        if (p.exitValue() != 0) throw new IOException("D8 failed:\n" + new String(Files.readAllBytes(log), Bytes.UTF8));
    }

    private static List<Path> filesIn(Path dir) throws IOException {
        try (Stream<Path> s = Files.walk(dir)) {
            return s.filter(Files::isRegularFile).sorted().collect(Collectors.toList());
        }
    }
}
