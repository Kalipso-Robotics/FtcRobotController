package android.content.pm;

/** Stands in for Android's class. */
public class PackageManager {
    public long lastUpdateTime;

    public PackageInfo getPackageInfo(String name, int flags) {
        PackageInfo p = new PackageInfo();
        p.lastUpdateTime = lastUpdateTime;
        return p;
    }
}
