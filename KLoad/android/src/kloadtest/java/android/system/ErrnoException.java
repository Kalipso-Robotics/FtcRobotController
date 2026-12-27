package android.system;

/** Stands in for Android's class. */
public final class ErrnoException extends Exception {
    public final int errno;

    public ErrnoException(String message) {
        this(message, 0);
    }

    public ErrnoException(String message, int errno) {
        super(message);
        this.errno = errno;
    }
}
