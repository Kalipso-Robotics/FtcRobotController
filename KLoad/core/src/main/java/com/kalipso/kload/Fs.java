package com.kalipso.kload;

import java.io.IOException;
import java.util.List;

/**
 * The few file operations K Load uses. Paths are relative, with "/" between parts; "" is the root.
 *
 * Nothing is durable until it is synced. {@link #write} needs {@link #sync}. {@link #rename} and
 * {@link #delete} need {@link #syncDir} on the folder. The crash tests replace this interface with
 * a disk that loses everything that was not synced.
 */
public interface Fs {
    /** Reads a whole file. Throws if it is missing or longer than {@code max} bytes. */
    byte[] read(String path, long max) throws IOException;

    /** False only if the file is surely missing. Throws if storage can't tell. */
    boolean exists(String path) throws IOException;

    /** File names in a folder. Empty if the folder is missing. */
    List<String> list(String dir) throws IOException;

    void mkdirs(String dir) throws IOException;

    /** Creates or replaces a file. */
    void write(String path, byte[] data) throws IOException;

    /** Forces a file's content to storage. */
    void sync(String path) throws IOException;

    /** Moves a file, replacing the target in one step. */
    void rename(String from, String to) throws IOException;

    /** Deletes a file. A missing file is not an error. */
    void delete(String path) throws IOException;

    /** Forces a folder's names (creates, renames, deletes) to storage. */
    void syncDir(String dir) throws IOException;
}
