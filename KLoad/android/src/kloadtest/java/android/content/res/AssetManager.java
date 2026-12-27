package android.content.res;

import java.io.ByteArrayInputStream;
import java.io.FileNotFoundException;
import java.io.IOException;
import java.io.InputStream;
import java.util.HashMap;
import java.util.Map;

/** Stands in for Android's class. */
public class AssetManager {
    public final Map<String, String> files = new HashMap<String, String>();

    public InputStream open(String name) throws IOException {
        String text = files.get(name);
        if (text == null) throw new FileNotFoundException(name);
        return new ByteArrayInputStream(text.getBytes("UTF-8"));
    }
}
