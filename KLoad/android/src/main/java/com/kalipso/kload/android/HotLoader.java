package com.kalipso.kload.android;

import com.kalipso.kload.HotNames;
import dalvik.system.PathClassLoader;

/**
 * Takes hot classes only from the bundle and everything else only from the installed app.
 *
 * Not a DexClassLoader: on Android 7 that compiles the whole jar ahead of time before it returns. On a
 * Control Hub with 1,363 team classes, loading took 3.8 s with it and 0.5 s without. The code still gets
 * compiled while it runs, as it does after a normal install.
 */
final class HotLoader extends PathClassLoader {
    private final HotNames names;

    HotLoader(String jar, ClassLoader app, HotNames names) {
        super(jar, null, app);
        this.names = names;
    }

    @Override
    protected Class<?> loadClass(String name, boolean resolve) throws ClassNotFoundException {
        if (!names.isHot(name)) return getParent().loadClass(name);
        synchronized (this) {
            Class<?> c = findLoadedClass(name);
            if (c != null) return c;
            try {
                return findClass(name);
            } catch (ClassNotFoundException e) {
                // The build makes R, so it is never in the bundle. An R the team wrote itself is, and wins.
                if (!name.matches(".*\\.R(\\$[^.]*)?")) throw e;
                return getParent().loadClass(name);
            }
        }
    }
}
