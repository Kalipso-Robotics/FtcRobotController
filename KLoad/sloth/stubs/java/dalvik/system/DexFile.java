package dalvik.system;
import java.io.IOException;
import java.util.*;
import java.util.zip.*;
/**
 * Test stub. ASSUMPTION, not checked on a hub: Android refuses a cut-off jar with an IOException that
 * starts "No original dex files found for dex location". Sloth 0.2.4 looks for exactly that text.
 */
public class DexFile {
    private final ZipFile zip;
    public DexFile(String path) throws IOException {
        try {
            zip = new ZipFile(path);
        } catch (IOException e) {
            throw new IOException("No original dex files found for dex location " + path);
        }
    }
    public Enumeration<String> entries() { return Collections.enumeration(Arrays.asList("org.firstinspires.ftc.teamcode.Drive")); }
    public void close() throws IOException { zip.close(); }
}
