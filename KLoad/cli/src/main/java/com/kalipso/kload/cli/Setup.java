package com.kalipso.kload.cli;

import com.kalipso.kload.Bundle;
import com.kalipso.kload.Bytes;
import com.kalipso.kload.Keys;
import com.kalipso.kload.Refused;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.security.GeneralSecurityException;
import java.util.Arrays;
import java.util.Collections;
import java.util.UUID;

/**
 * Gets a laptop ready without anyone typing anything. Every debug build runs it, so the first normal
 * install already trusts the laptop it came from. That gives nobody new rights: whoever can install
 * the app can already run any code on the robot.
 */
final class Setup {
    private static final String HEADER = "# Laptops that may send code with K Load. These are public halves, so commit this file.\n"
            + "# To shut a laptop out, put # in front of its line and do a full install. A deleted line can come back in a git merge.\n";
    /** Two people can add a laptop on the same day. Git then keeps both lines instead of a conflict. */
    private static final String MERGE = "kload.keys merge=union\n";

    private Setup() {
    }

    /** Returns true if it added this laptop to the list. */
    static boolean run(Path key, Path list, String name) throws IOException, GeneralSecurityException {
        Path pub = KeyFile.publicHalf(key);
        if (!Files.exists(key)) {
            // The robot tells laptops apart by name. A random one says nothing about its owner.
            try {
                KeyFile.create(key, name != null ? name : "laptop-" + UUID.randomUUID().toString().substring(0, 8));
            } catch (IOException e) {
                if (!Files.exists(key)) throw e; // Otherwise another build just made it.
            }
        }
        if (!Files.exists(pub)) throw new IOException(pub + " is missing. Delete " + key + " and run this again to make a new pair");
        String line = new String(Files.readAllBytes(pub), Bytes.UTF8).trim();
        if (!pair(key, line)) throw new IOException(key + " and " + pub + " are damaged or don't belong together. Delete both and run this again");
        String half = line.substring(line.indexOf(' ') + 1);
        String text = Files.exists(list) ? new String(Files.readAllBytes(list), Bytes.UTF8) : "";
        boolean there = false;
        for (String l : text.split("\n")) {
            // People write why after the key. Keys.parse reads it the same way.
            if (!Arrays.asList(l.split("\\W+")).contains(half)) continue;
            if (l.trim().startsWith("#")) throw new IOException("this laptop is shut out in kload.keys. To let it back in, remove the # in front of its line");
            there = true;
        }
        if (there) return false;
        Files.createDirectories(list.toAbsolutePath().getParent());
        Path rules = list.resolveSibling(".gitattributes");
        String now = Files.exists(rules) ? new String(Files.readAllBytes(rules), Bytes.UTF8) : "";
        if (!now.contains(MERGE.trim())) append(rules, now, MERGE);
        append(list, text, (text.isEmpty() ? HEADER : "") + line + "\n");
        return true;
    }

    private static boolean pair(Path key, String line) throws IOException {
        try {
            Bundle.open(Bundle.sign(1, Bytes.sha256(new byte[0]), "", Collections.singletonMap("x", new byte[0]), KeyFile.read(key)), Keys.parse(line));
            return true;
        } catch (GeneralSecurityException | IllegalArgumentException | Refused e) {
            return false;
        }
    }

    private static void append(Path file, String now, String more) throws IOException {
        String gap = now.isEmpty() || now.endsWith("\n") ? "" : "\n";
        Files.write(file, (gap + more).getBytes(Bytes.UTF8), StandardOpenOption.CREATE, StandardOpenOption.APPEND);
    }
}
