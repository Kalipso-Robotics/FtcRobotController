package com.kalipso.kload;

import java.util.HashMap;
import java.util.Map;

/**
 * What survives a power cut. One small text file, always replaced whole.
 * A bundle id, {@link #BASE} for the code inside the installed app, or {@link #NONE}.
 */
final class State {
    static final String BASE = "base";
    static final String NONE = "none";

    /** SHA-256 of the installed app. A full install replaces it, and that drops every hot bundle. */
    String app = NONE;
    /** The highest build number ever accepted. Never goes down. */
    long highest = 0;
    /** None after a failure: then no team code runs, and failedWhy says why. */
    String current = BASE;
    /** True once the current bundle has run through its health window. */
    boolean good = true;
    /** Starts of the current bundle while it is on trial. */
    int tries = 0;
    String pending = NONE;
    String failed = NONE;
    String failedWhy = "";

    State copy() {
        State s = new State();
        s.app = app;
        s.highest = highest;
        s.current = current;
        s.good = good;
        s.tries = tries;
        s.pending = pending;
        s.failed = failed;
        s.failedWhy = failedWhy;
        return s;
    }

    byte[] encode() {
        String body = "app " + app + "\nhighest " + highest + "\ncurrent " + current + "\ngood " + good
                + "\ntries " + tries + "\npending " + pending
                + "\nfailed " + failed + "\nwhy " + Bytes.oneLine(failedWhy) + "\n";
        return (body + "sum " + Bytes.sha256(body.getBytes(Bytes.UTF8)) + "\n").getBytes(Bytes.UTF8);
    }

    /** Null if the file is damaged in any way. */
    static State decode(byte[] data) {
        try {
            String text = new String(data, Bytes.UTF8);
            int cut = text.lastIndexOf("sum ");
            String body = text.substring(0, cut);
            if (!text.substring(cut).equals("sum " + Bytes.sha256(body.getBytes(Bytes.UTF8)) + "\n")) return null;
            Map<String, String> m = new HashMap<String, String>();
            for (String line : body.split("\n")) {
                int sp = line.indexOf(' ');
                m.put(line.substring(0, sp), line.substring(sp + 1));
            }
            State s = new State();
            s.app = m.get("app");
            s.highest = Long.parseLong(m.get("highest"));
            s.current = m.get("current");
            s.good = Boolean.parseBoolean(m.get("good"));
            s.tries = Integer.parseInt(m.get("tries"));
            s.pending = m.get("pending");
            s.failed = m.get("failed");
            s.failedWhy = m.get("why");
            return s;
        } catch (RuntimeException e) {
            return null;
        }
    }
}
