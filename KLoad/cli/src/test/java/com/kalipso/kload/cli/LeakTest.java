package com.kalipso.kload.cli;
import static org.junit.Assert.*;
import java.util.*;
import org.junit.Test;
/** Lines that could reach a run log, and the words that must not. */
public class LeakTest {
    static final String[][] LINES = {
        {"ssid=\"Pit WiFi\" password: hunter2", "Pit WiFi", "hunter2"},
        {"SSID: 23346 RC net", "23346 RC", "RC net"},
        {"SSID=KalipsoPit, BSSID: 02:00:00:00:00:00", "KalipsoPit"},
        {"{\"ssid\":\"Pit WiFi\",\"password\":\"hunter2 x\"}", "Pit WiFi", "hunter2"},
        {"password is hunter2", "hunter2"},
        {"passwd=hunter2 pwd=hunter3", "hunter2", "hunter3"},
        {"apiKey=sk-abcdef123 api_key: zzz999", "sk-abcdef123", "zzz999"},
        {"Authorization: Bearer abc.def.ghi", "abc.def.ghi"},
        {"network name: Pit WiFi", "Pit WiFi"},
        {"open failed: /Users/jane/x C:\\Users\\jane\\y /home/jane/z", "jane"},
        {"C:\\Users\\Jane Doe\\AppData\\x", "Jane", "Doe"},
        {"key 3041020100301306072a8648ce3d020106082a8648ce3d030107", "3041020100301306"},
        {"base64 key MEECAQAwEwYHKoZIzj0CAQYIKoZIzj0DAQcEJzAlAgEBBCB0", "MEECAQAwEwYH"},
    };
    @Test public void nothingPrivate() {
        List<String> bad = new ArrayList<>();
        for (String[] l : LINES) { String c = RunLog.clean(l[0]); for (int i = 1; i < l.length; i++) if (c.contains(l[i])) { bad.add("\"" + l[0] + "\" became \"" + c + "\""); break; } }
        assertTrue(bad.size() + " of " + LINES.length + " lines leak:\n  " + String.join("\n  ", bad), bad.isEmpty());
    }
}
