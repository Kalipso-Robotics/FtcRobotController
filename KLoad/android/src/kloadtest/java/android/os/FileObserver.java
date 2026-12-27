package android.os;

/** Stands in for Android's class. The SDK watches its own folders with it. */
public abstract class FileObserver {
    public static final int ALL_EVENTS = Integer.parseInt("4095");

    public FileObserver(String path) {
    }

    public FileObserver(String path, int mask) {
    }

    public void startWatching() {
    }

    public void stopWatching() {
    }

    public abstract void onEvent(int event, String path);
}
