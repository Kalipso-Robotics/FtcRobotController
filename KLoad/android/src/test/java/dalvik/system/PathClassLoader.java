package dalvik.system;

import java.io.File;
import java.net.MalformedURLException;
import java.net.URL;
import java.net.URLClassLoader;

/** Stands in for Android's: reads ordinary classes from the jar instead of dex. */
public class PathClassLoader extends URLClassLoader {
    public PathClassLoader(String jar, String libs, ClassLoader parent) {
        super(new URL[]{url(jar)}, parent);
    }

    private static URL url(String jar) {
        try {
            return new File(jar).toURI().toURL();
        } catch (MalformedURLException e) {
            throw new IllegalArgumentException(e);
        }
    }
}
