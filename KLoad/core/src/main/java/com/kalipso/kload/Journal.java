package com.kalipso.kload;

import java.io.File;
import java.io.FileOutputStream;
import java.io.RandomAccessFile;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.TimeZone;

/**
 * K Load's diary on the robot: what came in, what was checked, what runs. The laptop copies it after
 * each deploy. Two small files, so it can't fill the storage. Nothing depends on it: every problem
 * in here is swallowed, and a line that is lost is just lost.
 *
 * Written only while the app starts and on K Load's own thread, never on an OpMode's.
 */
public final class Journal {
    public static final String NAME = "log.txt", OLDER = "log.1.txt";
    static final int LIMIT = 64 * 1024;

    private final File folder;
    private boolean started = false;

    public Journal(File folder) {
        this.folder = folder;
    }

    /** Adds one line: the robot's clock in UTC, then the text. Never throws. */
    public synchronized void note(String text) {
        try {
            File now = new File(folder, NAME);
            if (!folder.isDirectory()) folder.mkdirs();
            if (now.length() > LIMIT) {
                File older = new File(folder, OLDER);
                older.delete();
                if (!now.renameTo(older)) now.delete();
            }
            SimpleDateFormat clock = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss.SSS'Z'", Locale.US);
            clock.setTimeZone(TimeZone.getTimeZone("UTC"));
            String line = clock.format(new Date()) + "  " + Bytes.oneLine(text) + "\n";
            // The last line may have been cut off by a power loss.
            if (!started && !endsClean(now)) line = "\n" + line;
            FileOutputStream out = new FileOutputStream(now, true);
            try {
                out.write(line.getBytes(Bytes.UTF8));
                out.getFD().sync();
            } finally {
                out.close();
            }
            started = true;
        } catch (Throwable t) {
            // A diary must never stop the robot.
        }
    }

    private static boolean endsClean(File f) throws java.io.IOException {
        if (f.length() == 0) return true;
        RandomAccessFile in = new RandomAccessFile(f, "r");
        try {
            in.seek(f.length() - 1);
            return in.read() == '\n';
        } finally {
            in.close();
        }
    }
}
