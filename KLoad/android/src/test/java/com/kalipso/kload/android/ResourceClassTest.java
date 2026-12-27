package com.kalipso.kload.android;
import static org.junit.Assert.*;
import com.kalipso.kload.HotNames;
import java.io.*; import java.nio.file.*; import java.util.zip.*;
import org.junit.Test;
/** Team code that uses R (sounds, layouts). Uses the real compiled classes and the real bundle content list. */
public class ResourceClassTest {
    @Test public void hotCodeCanUseTheTeamsResourceIds() throws Exception {
        Path classes = Paths.get(System.getProperty("classes"));           // javac output that kload packs
        File installed = new File(System.getProperty("rjar"));             // R as the APK has it
        File jar = File.createTempFile("hot", ".jar");
        try (ZipOutputStream z = new ZipOutputStream(new FileOutputStream(jar))) {
            String n = "org/firstinspires/ftc/teamcode/ZzR.class";
            z.putNextEntry(new ZipEntry(n)); z.write(Files.readAllBytes(classes.resolve(n)));
        }
        ClassLoader app = new java.net.URLClassLoader(new java.net.URL[]{installed.toURI().toURL()}, getClass().getClassLoader());
        assertNotNull(app.loadClass("org.firstinspires.ftc.teamcode.R$string"));
        HotLoader hot = new HotLoader(jar.getPath(), app, new HotNames("org.firstinspires.ftc.teamcode"));
        Class<?> c = Class.forName("org.firstinspires.ftc.teamcode.ZzR", false, hot); // what KLoad.load checks
        Object it = c.getDeclaredConstructor().newInstance();
        try { c.getMethod("id").invoke(it); }
        catch (java.lang.reflect.InvocationTargetException e) { fail("load said fine, then the OpMode died with " + e.getCause()); }
    }
}
