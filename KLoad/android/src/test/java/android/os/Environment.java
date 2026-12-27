package android.os;

import java.io.File;

/** Stands in for Android's class, which needs a phone. */
public class Environment {
    public static final String MEDIA_MOUNTED = "mounted";
    public static File getExternalStorageDirectory() { return new File(System.getProperty("java.io.tmpdir"), "kload-fake-sdcard"); }
    public static String getExternalStorageState() { return MEDIA_MOUNTED; }
    public static File getDataDirectory() { return getExternalStorageDirectory(); }
}
