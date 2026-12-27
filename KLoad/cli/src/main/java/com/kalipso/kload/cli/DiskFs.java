package com.kalipso.kload.cli;

import com.kalipso.kload.Fs;
import java.io.IOException;
import java.nio.channels.FileChannel;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.nio.file.StandardOpenOption;
import java.util.ArrayList;
import java.util.List;
import java.util.stream.Stream;

/** {@link Fs} on a laptop. Used by the simulated robot, so the engine also runs on a real disk. */
public final class DiskFs implements Fs {
    private final Path root;

    public DiskFs(Path root) throws IOException {
        this.root = Files.createDirectories(root);
    }

    private Path at(String path) {
        return root.resolve(path);
    }

    @Override
    public byte[] read(String path, long max) throws IOException {
        if (Files.size(at(path)) > max) throw new IOException(path + " is over " + max + " bytes");
        return Files.readAllBytes(at(path));
    }

    @Override
    public boolean exists(String path) {
        return Files.exists(at(path));
    }

    @Override
    public List<String> list(String dir) throws IOException {
        List<String> out = new ArrayList<>();
        if (!Files.isDirectory(at(dir))) return out;
        try (Stream<Path> s = Files.list(at(dir))) {
            s.filter(Files::isRegularFile).forEach(p -> out.add(p.getFileName().toString()));
        }
        return out;
    }

    @Override
    public void mkdirs(String dir) throws IOException {
        Files.createDirectories(at(dir));
    }

    @Override
    public void write(String path, byte[] data) throws IOException {
        Files.write(at(path), data);
    }

    @Override
    public void sync(String path) throws IOException {
        try (FileChannel c = FileChannel.open(at(path), StandardOpenOption.WRITE)) {
            c.force(true);
        }
    }

    @Override
    public void rename(String from, String to) throws IOException {
        Files.move(at(from), at(to), StandardCopyOption.ATOMIC_MOVE, StandardCopyOption.REPLACE_EXISTING);
    }

    @Override
    public void delete(String path) throws IOException {
        Files.deleteIfExists(at(path));
    }

    @Override
    public void syncDir(String dir) throws IOException {
        // Windows can't open a folder to sync it. Only the pretend robot runs there, never a real one.
        if (System.getProperty("os.name").startsWith("Windows")) return;
        try (FileChannel c = FileChannel.open(at(dir), StandardOpenOption.READ)) {
            c.force(true);
        }
    }
}
