package org.firstinspires.ftc.robotcore.internal.files;
/** Test stub. Constants are the values in Linux inotify.h. The test calls onEvent itself. */
public class RecursiveFileObserver {
    public static final int CLOSE_WRITE = 0x8, CREATE = 0x100, DELETE_SELF = 0x400, MOVE_SELF = 0x800, IN_Q_OVERFLOW = 0x4000;
    public enum Mode { RECURSIVE, NONRECURSVIVE }
    public interface Listener { void onEvent(int event, java.io.File file); }
    public static int mask;
    public RecursiveFileObserver(java.io.File f, int m, Mode mode, Listener l) { mask = m; }
    public void startWatching() { }
    public void stopWatching() { }
}
