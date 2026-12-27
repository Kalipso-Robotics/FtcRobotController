package com.kalipso.kload.cli;

import com.kalipso.kload.Bytes;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

/** A shell script that Java can start by its path, also on Windows. */
final class Script {
    static final boolean WINDOWS = System.getProperty("os.name").startsWith("Windows");
    /** The stand-in adb, quoted for use in a script. */
    static final String ADB = "'" + System.getProperty("fake.adb") + "'";

    /** Writes the script and returns what to start. On Windows that is a small .exe next to it. */
    static String write(Path at, String body) throws IOException {
        Path sh = WINDOWS ? at.resolveSibling(at.getFileName() + ".sh") : at;
        Files.write(sh, ("#!/bin/sh\n" + body + "\n").getBytes(Bytes.UTF8));
        if (!WINDOWS) {
            if (!sh.toFile().setExecutable(true)) throw new IOException("can't make " + sh + " executable");
            return sh.toString();
        }
        return Files.copy(Path.of(System.getProperty("launcher")), at.resolveSibling(at.getFileName() + ".exe")).toString();
    }

    /** A path as a script needs it: a backslash means something else there. */
    static String path(Path p) {
        return WINDOWS ? p.toString().replace('\\', '/') : p.toString();
    }
}
