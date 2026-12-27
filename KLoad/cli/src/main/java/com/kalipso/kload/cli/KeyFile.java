package com.kalipso.kload.cli;

import com.kalipso.kload.Bytes;
import com.kalipso.kload.Keys;
import java.io.IOException;
import java.nio.channels.FileChannel;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.nio.file.attribute.PosixFilePermission;
import java.nio.file.attribute.PosixFilePermissions;
import java.security.GeneralSecurityException;
import java.security.KeyFactory;
import java.security.KeyPair;
import java.security.KeyPairGenerator;
import java.security.PrivateKey;
import java.security.spec.ECGenParameterSpec;
import java.security.spec.PKCS8EncodedKeySpec;
import java.util.Set;
import java.util.concurrent.TimeUnit;

/** The laptop's private key. It lives in the home folder and never inside a repo. */
public final class KeyFile {
    private KeyFile() {
    }

    public static Path standard() {
        return Path.of(System.getProperty("user.home"), ".kload", "signing.key");
    }

    /** Where the public line of this key is kept. */
    static Path publicHalf(Path key) {
        return key.resolveSibling(key.getFileName().toString().replaceAll("\\.key$", "") + ".pub");
    }

    /** With links followed, also for a file that isn't there yet. */
    private static Path real(Path p) throws IOException {
        return Files.exists(p) || p.getParent() == null ? p.toRealPath() : real(p.getParent()).resolve(p.getFileName());
    }

    /** Makes a key, keeps its public line next to it, and returns that line to put in the app. */
    public static synchronized String create(Path file, String name) throws IOException, GeneralSecurityException {
        if (!name.matches("[A-Za-z0-9._-]{1,40}")) throw new IOException("use letters, digits, dot, dash or underscore in the name");
        Path full = real(file.toAbsolutePath());
        for (Path p = full.getParent(); p != null; p = p.getParent()) {
            // Someone would commit it sooner or later. Some people keep their whole home folder in
            // git, and there an ignored key is fine.
            if (!Files.exists(p.resolve(".git"))) continue;
            if (p.equals(real(Path.of(System.getProperty("user.home")).toAbsolutePath())) && ignored(p, full)) continue;
            throw new IOException("refusing to put a private key inside the git repo " + p + ", where it could be committed."
                    + " If that is your home folder, add .kload/ to its .gitignore and run this again");
        }
        Files.createDirectories(full.getParent());
        // Two builds can start at the same moment.
        try (FileChannel c = FileChannel.open(full.resolveSibling(full.getFileName() + ".lock"), StandardOpenOption.CREATE, StandardOpenOption.WRITE)) {
            c.lock(); // Until the file is closed.
            return make(full, name);
        }
    }

    private static String make(Path full, String name) throws IOException, GeneralSecurityException {
        if (Files.exists(full) && Files.size(full) == 0) {
            throw new IOException(full + " is empty, so an earlier run was stopped half way. Delete it and run this again");
        }
        if (Files.exists(full)) throw new IOException(full + " already exists. I won't overwrite a key");
        KeyPairGenerator g = KeyPairGenerator.getInstance("EC");
        g.initialize(new ECGenParameterSpec("secp256r1"));
        KeyPair pair = g.generateKeyPair();
        // Written next to it and then renamed, so a stopped run leaves no half key.
        Path half = full.resolveSibling(full.getFileName() + ".new");
        Files.deleteIfExists(half);
        if (full.getFileSystem().supportedFileAttributeViews().contains("posix")) {
            Set<PosixFilePermission> mine = PosixFilePermissions.fromString("rw-------");
            Files.createFile(half, PosixFilePermissions.asFileAttribute(mine));
        } else {
            Files.createFile(half);
        }
        Files.write(half, Bytes.hex(pair.getPrivate().getEncoded()).getBytes(Bytes.UTF8), StandardOpenOption.WRITE);
        String line = Keys.line(name, pair.getPublic());
        // Before the key, so whoever sees the key finds its public half too.
        Files.write(publicHalf(full), (line + "\n").getBytes(Bytes.UTF8));
        Files.move(half, full);
        return line;
    }

    private static boolean ignored(Path repo, Path file) {
        try {
            Process p = new ProcessBuilder("git", "-C", repo.toString(), "check-ignore", "-q", file.toString()).start();
            return p.waitFor(10, TimeUnit.SECONDS) && p.exitValue() == 0;
        } catch (IOException e) {
            return false;
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return false;
        }
    }

    public static PrivateKey read(Path file) throws IOException, GeneralSecurityException {
        if (!Files.exists(file)) throw new IOException("no signing key at " + file + ". Make one with: gradlew kloadSetup");
        byte[] der = Bytes.unhex(new String(Files.readAllBytes(file), Bytes.UTF8).trim());
        return KeyFactory.getInstance("EC").generatePrivate(new PKCS8EncodedKeySpec(der));
    }
}
