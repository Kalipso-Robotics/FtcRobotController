package com.kalipso.kload.cli;

import com.kalipso.kload.Bytes;
import java.io.IOException;
import java.nio.file.FileAlreadyExistsException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/**
 * One text file per run, for finding out later what happened. It stays on this laptop. Each line is
 * written at once, so a stopped run still leaves its log. A log that can't be written never stops a run.
 */
public final class RunLog {
    static final int KEEP = 50;
    private static final DateTimeFormatter NAME = DateTimeFormatter.ofPattern("yyyy-MM-dd_HH-mm-ss-SSS");
    private static final DateTimeFormatter CLOCK = DateTimeFormatter.ofPattern("HH:mm:ss.SSS");
    // A name with a space in it counts if more of the path follows.
    private static final Pattern FOLDER_OF_SOMEONE = Pattern.compile("(?i)([a-z]:)?[/\\\\](Users|home)[/\\\\]([^/\\\\:'\"\r\n]+(?=[/\\\\])|[^/\\\\\\s:'\"]+)");
    // An unquoted value may hold spaces, so it goes to the next comma or the end of the line.
    private static final Pattern SECRET = Pattern.compile(
            "(?i)(ssid|network name|password|passwd|pwd|passphrase|psk|token|secret|api[_-]?key)(\"?\\s*[=:]\\s*|\\s+is\\s+)(\"[^\"]*\"|[^,;}\r\n]+)");
    private static final Pattern BEARER = Pattern.compile("(?i)(bearer\\s+)[A-Za-z0-9._~+/=-]+");
    /** A key in base64 form. */
    private static final Pattern BASE64_KEY = Pattern.compile("(?<![A-Za-z0-9+/])M[E-I][A-Za-z0-9+/]{30,}={0,2}");
    private static final Pattern LONG_HEX = Pattern.compile("[0-9a-fA-F]{33,}");

    private Path file;
    private boolean ended = false;

    private RunLog(Path file) {
        this.file = file;
    }

    /** Keeps no log. */
    static RunLog off() {
        return new RunLog(null);
    }

    /** Goes on with a file that Gradle started. */
    static RunLog on(Path file) {
        return new RunLog(file);
    }

    /** Starts a new file in this folder and drops the oldest ones. */
    static RunLog in(Path folder) {
        try {
            Files.createDirectories(folder);
            Path ignore = folder.resolve(".gitignore");
            if (!Files.exists(ignore)) Files.write(ignore, "*\n".getBytes(Bytes.UTF8));
            List<Path> old;
            try (Stream<Path> s = Files.list(folder)) {
                old = s.filter(p -> p.toString().endsWith(".log")).sorted().collect(Collectors.toList());
            }
            for (int i = 0; i <= old.size() - KEEP; i++) Files.deleteIfExists(old.get(i));
            while (true) {
                Path f = folder.resolve(LocalDateTime.now().format(NAME) + ".log");
                try {
                    return new RunLog(Files.createFile(f));
                } catch (FileAlreadyExistsException e) {
                    // Another run started in the same millisecond.
                }
            }
        } catch (IOException | RuntimeException e) {
            System.err.println("kload: no log for this run, because its folder can't be written: " + e.getMessage());
            return off();
        }
    }

    /** Null if there is no log. */
    synchronized Path file() {
        return file;
    }

    synchronized void line(String text) {
        if (file == null) return;
        String time = LocalDateTime.now().format(CLOCK);
        StringBuilder b = new StringBuilder();
        for (String l : clean(text).split("\n")) b.append(time).append("  ").append(l).append('\n');
        try {
            Files.write(file, b.toString().getBytes(Bytes.UTF8), StandardOpenOption.CREATE, StandardOpenOption.APPEND);
        } catch (IOException | RuntimeException e) {
            file = null;
            System.err.println("kload: the log stops here, because it can't be written: " + e.getMessage());
        }
    }

    /** Says that a step starts. Give the result to {@link #done}. */
    long start(String step) {
        line("start " + step);
        return System.nanoTime();
    }

    void done(String step, long started, String more) {
        line("done  " + step + "  " + (System.nanoTime() - started) / 1_000_000 + " ms" + (more.isEmpty() ? "" : "  " + more));
    }

    /** The last word. Only the first call counts, so a Ctrl-C after the end changes nothing. */
    synchronized void end(String result) {
        if (ended) return;
        ended = true;
        line("RESULT " + result);
    }

    /** Takes out keys, passwords, Wi-Fi names, and anything that says who owns this laptop. */
    static String clean(String s) {
        String home = System.getProperty("user.home", "");
        if (home.length() > 1) s = s.replace(home, "~").replace(home.replace('\\', '/'), "~");
        s = FOLDER_OF_SOMEONE.matcher(s).replaceAll("~");
        for (String name : new String[]{System.getProperty("user.name"), System.getenv("COMPUTERNAME"), System.getenv("HOSTNAME")}) {
            if (name != null && name.length() > 1) {
                s = Pattern.compile("(?<![\\p{L}\\d])" + Pattern.quote(name) + "(?![\\p{L}\\d])", Pattern.CASE_INSENSITIVE).matcher(s).replaceAll("<me>");
            }
        }
        s = BEARER.matcher(s).replaceAll("$1<hidden>");
        s = SECRET.matcher(s).replaceAll("$1$2<hidden>");
        s = BASE64_KEY.matcher(s).replaceAll("<hidden>");
        Matcher m = LONG_HEX.matcher(s);
        StringBuffer out = new StringBuffer();
        // SHA-256 names are public, and twelve letters are enough to tell them apart. Longer is a key or a signature.
        while (m.find()) m.appendReplacement(out, m.group().length() == 64 ? m.group().substring(0, 12) : "<hidden>");
        return m.appendTail(out).toString();
    }
}
