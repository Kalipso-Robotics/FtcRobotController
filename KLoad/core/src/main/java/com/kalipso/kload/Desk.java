package com.kalipso.kload;

import java.io.IOException;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;

/**
 * The shared folder where a laptop hands over bundles and reads answers.
 *
 * <pre>
 * upload/   adb writes here. The robot never reads it, so a cut-off copy is harmless. It is deleted later.
 * inbox/    the laptop moves finished uploads here in one step, named bundle-id.install.kload.
 * taken/    the robot moves a bundle here before it reads it. So a laptop that manages to delete
 *           its file from inbox/ knows the robot never had it.
 * answers/  the robot writes one small file per bundle, replaced whole, ending in "end".
 *           "waiting" carries a beat that keeps changing, because a file that stopped changing says
 *           nothing about now. It is deleted before anything that could start the bundle, so it
 *           can't outlive the truth. "stopping" names the OpMode that has to end for the bundle. It stays
 *           there until the new app has started, so that the laptop can say what was stopped.
 * status    what is running, for the laptop to read before it deploys.
 * sources/  one list of source files, of the code that is running. Named by its bundle, or by the
 *           install, so a name never gets other contents.
 * ping/     the laptop puts a file here and the robot deletes it. That shows that this app is alive
 *           and that status is its own, not left by one that is gone.
 * </pre>
 *
 * Anyone with adb can write here, so nothing in it is trusted until {@link Engine#accept}.
 */
public final class Desk {
    private static final String END = ".kload";
    /** Every answer and status is this many bytes. More than the longest one. */
    static final int SIZE = 2048;
    private final Fs shared;
    private final Engine engine;
    private final Map<String, String> written = new HashMap<String, String>();
    private final Set<String> watched = new HashSet<String>();
    private final Map<String, String> noted = new HashMap<String, String>();
    /** Looks after which an upload that was there at the start is given up. Over 100 s, and a laptop stops after 70. */
    static final int UPLOAD_LOOKS = 400;
    private final Set<String> leftUploads = new HashSet<String>();
    private long polls = 0;
    private boolean open = false;
    /** False while the robot is still starting. Then new code is "loading" and not yet "trial". */
    boolean listed = true;

    public Desk(Fs shared, Engine engine) {
        this.shared = shared;
        this.engine = engine;
    }

    /** Gets the folder ready. If it fails, {@link #poll} tries again. */
    public void open() throws IOException {
        for (String d : new String[]{"upload", "inbox", "taken", "answers", "sources", "ping"}) shared.mkdirs(d);
        // Not deleted yet: every push restarts the app, and another laptop may be in the middle of its own.
        leftUploads.clear();
        leftUploads.addAll(shared.list("upload"));
        // A laptop may still wait for the end of a trial that a newer push cut short with this restart.
        for (String id : shared.list("answers")) {
            if (Bytes.isSha256(id) && new String(shared.read("answers/" + id, SIZE), Bytes.UTF8).matches("(?s)phase (trial|loading)\n.*")) watched.add(id);
        }
        for (String d : new String[]{"taken", "answers", "sources"}) {
            for (String f : shared.list(d)) shared.delete(d + "/" + f);
        }
        written.clear();
        watched.addAll(engine.known());
        if (engine.sources() != null) {
            String list = "sources/" + (engine.running().equals(State.BASE) ? engine.app() : engine.running());
            shared.write(list + ".new", engine.sources());
            shared.rename(list + ".new", list);
        }
        report();
        open = true;
    }

    /** What a laptop calls a bundle in inbox/. */
    public static String inboxName(String id, String app) {
        return id + "." + app + END;
    }

    /**
     * One look at the inbox. A bundle is checked and stored first, also while an OpMode runs, so that one that
     * is refused never stops the robot. Then the OpMode is stopped and the app restarts, all in this one look:
     * a bundle that can't start now is given up, because later nobody would expect it. The checks run on a
     * thread of the lowest priority, and only once for each push.
     */
    public void poll(boolean opModeActive) throws IOException {
        if (!open) open();
        polls++;
        for (String name : shared.list("inbox")) {
            if (!name.endsWith(END)) continue;
            String[] parts = name.substring(0, name.length() - END.length()).split("\\.");
            if (parts.length != 2 || !Bytes.isSha256(parts[0])) {
                shared.delete("inbox/" + name);
                continue;
            }
            String id = parts[0];
            retract(id);
            try {
                shared.rename("inbox/" + name, "taken/" + id);
            } catch (IOException gone) {
                continue; // The laptop took it back, or it is there again at the next look.
            }
            try {
                // Sent before a full install. The code in that install is newer.
                if (!parts[1].equals(engine.app())) throw new Refused("the app was installed again since you sent it. Deploy again");
                engine.note("received " + Engine.brief(id));
                engine.accept(shared.read("taken/" + id, Bundle.MAX_SIZE), id);
                watched.add(id);
            } catch (Refused e) {
                refuse(id, e.getMessage());
            } catch (IOException e) {
                refuse(id, "the robot could not read the upload: " + e.getMessage());
            } finally {
                shared.delete("taken/" + id);
            }
        }
        for (String id : engine.known()) if (engine.phase(id)[0].equals("waiting")) retract(id);
        String opMode = opModeActive && engine.due() ? engine.opMode() : null;
        if (opMode != null) {
            answer(engine.pending(), "stopping", opMode);
            engine.stop(opMode);
        }
        engine.tick();
        report();
        if (polls == UPLOAD_LOOKS) for (String f : leftUploads) shared.delete("upload/" + f);
        for (String f : shared.list("ping")) shared.delete("ping/" + f);
    }

    /** Brings answers and status up to date. Writes only what changed. */
    public void report() throws IOException {
        for (String id : watched) {
            String[] p = engine.phase(id);
            if (!listed && p[0].equals("trial")) p = new String[]{"loading", "the robot is still starting"};
            answer(id, p[0], p[1]);
        }
        put("status", "loader 2\nlibs " + engine.libs() + "\napp " + engine.app() + "\nhighest " + engine.highest()
                + "\nrunning " + engine.running() + "\nphase " + (engine.running().equals(State.BASE) ? "installed" : engine.running().equals(State.NONE) ? "stopped" : engine.phase(engine.running())[0])
                + "\npending " + engine.pending() + "\nfailed " + engine.failed() + "\nwhy " + engine.failedWhy() + "\nend\n");
    }

    private void refuse(String id, String why) throws IOException {
        // For the driver too, because the code from before this push still runs.
        engine.tell("K Load refused the last push, so the code from before it still runs. " + why);
        answer(id, "refused", why);
    }

    private void answer(String id, String phase, String why) throws IOException {
        // Every fourth look, about once a second on a robot.
        boolean live = phase.equals("waiting");
        String text = "phase " + phase + "\nwhy " + Bytes.oneLine(why) + (live ? "\nbeat " + polls / 4 : "") + "\nend\n";
        String said = phase + (why.isEmpty() ? "" : ", " + why);
        if (put("answers/" + id, text) && !said.equals(noted.put(id, said))) {
            engine.note("told the laptop about " + Engine.brief(id) + ": " + said);
        }
    }

    /** Takes an answer away before it can stop being true. If that fails, nothing may go on. */
    private void retract(String id) throws IOException {
        shared.delete("answers/" + id);
        written.remove("answers/" + id);
    }

    /**
     * Android 7 may tell the laptop a replaced file's old size for some seconds, which would cut off a
     * longer text. So all are the same size.
     */
    private static String pad(String text) {
        StringBuilder b = new StringBuilder(text.substring(0, text.length() - 4)).append("pad ");
        for (int n = text.getBytes(Bytes.UTF8).length + 5; n < SIZE; n++) b.append('.');
        return b.append("\nend\n").toString();
    }

    private boolean put(String path, String text) throws IOException {
        if (text.equals(written.get(path))) return false;
        shared.write(path + ".new", pad(text).getBytes(Bytes.UTF8));
        shared.rename(path + ".new", path);
        written.put(path, text);
        return true;
    }
}
