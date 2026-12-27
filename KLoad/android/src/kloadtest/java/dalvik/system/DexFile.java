package dalvik.system;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Enumeration;
import java.util.List;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

/** Stands in for Android's: lists ordinary classes in a jar instead of dex. */
public final class DexFile {
    private final List<String> names = new ArrayList<String>();

    public DexFile(String path) throws IOException {
        ZipFile z = new ZipFile(path);
        try {
            for (ZipEntry e : Collections.list(z.entries())) {
                String n = e.getName();
                if (n.endsWith(".class")) names.add(n.substring(0, n.length() - 6).replace('/', '.'));
            }
        } finally {
            z.close();
        }
    }

    public Enumeration<String> entries() {
        return Collections.enumeration(names);
    }

    public void close() {
    }
}
