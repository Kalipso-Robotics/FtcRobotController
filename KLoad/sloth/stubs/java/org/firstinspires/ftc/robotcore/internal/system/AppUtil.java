package org.firstinspires.ftc.robotcore.internal.system;
/** Test stub. */
public class AppUtil {
    public static final java.io.File FIRST_FOLDER = new java.io.File(System.getProperty("first.folder"));
    public static AppUtil getInstance() { return new AppUtil(); }
    public App getApplication() { return new App(); }
    public static App getDefContext() { return new App(); }
    public static String computeMd5(java.io.File f) { return "same-app"; }
    public static class App {
        public String getPackageCodePath() { return "base.apk"; }
        public String getPackageName() { return "app"; }
        public App getPackageManager() { return this; }
        public Info getPackageInfo(String n, int flags) { return new Info(); }
    }
    public static class Info { public long lastUpdateTime = 1; }
}
