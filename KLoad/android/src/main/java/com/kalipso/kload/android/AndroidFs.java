package com.kalipso.kload.android;

import android.system.ErrnoException;
import android.system.Os;
import android.system.OsConstants;
import com.kalipso.kload.Fs;
import java.io.EOFException;
import java.io.File;
import java.io.FileDescriptor;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.RandomAccessFile;
import java.util.ArrayList;
import java.util.List;

/** {@link Fs} on the Control Hub. Uses system calls that exist on Android 7. */
final class AndroidFs implements Fs {
    private final File root;

    AndroidFs(File root) {
        this.root = root;
    }

    private File at(String path) {
        return path.isEmpty() ? root : new File(root, path);
    }

    @Override
    public byte[] read(String path, long max) throws IOException {
        RandomAccessFile in = new RandomAccessFile(at(path), "r");
        try {
            if (in.length() > max) throw new IOException(path + " is over " + max + " bytes");
            byte[] data = new byte[(int) in.length()];
            in.readFully(data);
            return data;
        } catch (EOFException e) {
            throw new IOException(path + " changed while it was read");
        } finally {
            in.close();
        }
    }

    @Override
    public boolean exists(String path) throws IOException {
        // File.exists says no after any error. Then a robot with pushed code would look like a new install.
        try {
            Os.stat(at(path).getPath());
            return true;
        } catch (ErrnoException e) {
            if (e.errno == OsConstants.ENOENT) return false;
            throw new IOException("cannot look for " + path + ": " + e.getMessage(), e);
        }
    }

    @Override
    public List<String> list(String dir) {
        List<String> out = new ArrayList<String>();
        File[] files = at(dir).listFiles();
        if (files != null) for (File f : files) if (f.isFile()) out.add(f.getName());
        return out;
    }

    @Override
    public void mkdirs(String dir) throws IOException {
        File f = at(dir);
        if (!f.isDirectory() && !f.mkdirs() && !f.isDirectory()) throw new IOException("cannot make " + f);
    }

    @Override
    public void write(String path, byte[] data) throws IOException {
        FileOutputStream out = new FileOutputStream(at(path));
        try {
            out.write(data);
        } finally {
            out.close();
        }
    }

    @Override
    public void sync(String path) throws IOException {
        fsync(at(path), OsConstants.O_RDWR);
    }

    @Override
    public void syncDir(String dir) throws IOException {
        fsync(at(dir), OsConstants.O_RDONLY);
    }

    private static void fsync(File f, int how) throws IOException {
        try {
            FileDescriptor fd = Os.open(f.getPath(), how, 0);
            try {
                Os.fsync(fd);
            } finally {
                Os.close(fd);
            }
        } catch (ErrnoException e) {
            throw new IOException("sync " + f.getName() + ": " + e.getMessage(), e);
        }
    }

    @Override
    public void rename(String from, String to) throws IOException {
        try {
            Os.rename(at(from).getPath(), at(to).getPath());
        } catch (ErrnoException e) {
            throw new IOException("rename " + from + ": " + e.getMessage(), e);
        }
    }

    @Override
    public void delete(String path) throws IOException {
        // Not File.exists: the hub remembers shared files for a while after the laptop took them away.
        try {
            Os.remove(at(path).getPath());
        } catch (ErrnoException e) {
            if (e.errno != OsConstants.ENOENT) throw new IOException("cannot delete " + path + ": " + e.getMessage(), e);
        }
    }
}
