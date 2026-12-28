package com.kalipso.kload;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.Set;
import java.util.TreeMap;

/**
 * A disk that keeps only what was synced. At a power cut, each unsynced name change is kept or lost
 * on its own, in any combination, and each unsynced file may come back whole, empty, cut short or
 * scrambled. That is harsher than a real Android disk.
 */
final class SimFs implements Fs {
    static final class PowerCut extends Error {
        private static final long serialVersionUID = 1L;
    }

    /** How the disk treats unsynced work at a cut. */
    enum Loss { LOSE_ALL, KEEP_ALL, NAMES_WITHOUT_DATA, HALF_DATA, RANDOM }

    private static final class Node {
        byte[] data = new byte[0];
        boolean synced = false;
    }

    private static final class Change {
        final String from, to;
        final Node node;

        Change(String from, String to, Node node) {
            this.from = from;
            this.to = to;
            this.node = node;
        }

        boolean touches(String dir) {
            return from != null && parent(from).equals(dir) || to != null && parent(to).equals(dir);
        }
    }

    private final Set<String> dirs = new HashSet<String>(Arrays.asList(""));
    private Map<String, Node> visible = new TreeMap<String, Node>();
    private final Map<String, Node> durable = new TreeMap<String, Node>();
    private List<Change> changes = new ArrayList<Change>();
    /** Changing operations done so far. */
    int ops = 0;
    /** Cut the power just before this operation. */
    int cutAt = Integer.MAX_VALUE;
    /** Fail this operation with a full disk. */
    int failAt = Integer.MAX_VALUE;
    boolean failFromThereOn = false;
    /** Reading this file fails, as if the chip had a bad moment. */
    String unreadable;
    boolean dead = false;
    /** True if the planned power cut really happened. */
    boolean cutDone = false;
    /** Runs after every rename, so a test sees what others can read in between. */
    Runnable onRename;

    private static String parent(String path) {
        int i = path.lastIndexOf('/');
        return i < 0 ? "" : path.substring(0, i);
    }

    private void step() throws IOException {
        if (dead) throw new PowerCut();
        int n = ops++;
        if (n == cutAt) {
            dead = true;
            cutDone = true;
            throw new PowerCut();
        }
        if (n == failAt || failFromThereOn && n > failAt) throw new IOException("no space left (test)");
    }

    /** Turns the machine off and on again. */
    void restart(Loss loss, Random random) {
        for (Change c : changes) {
            boolean keep = loss == Loss.RANDOM ? random.nextBoolean() : loss != Loss.LOSE_ALL;
            if (keep) apply(durable, c);
        }
        for (Node n : durable.values()) {
            if (n.synced) continue;
            int how = loss == Loss.RANDOM ? random.nextInt(4) : loss == Loss.KEEP_ALL ? 0 : loss == Loss.HALF_DATA ? 1 : 2;
            if (how == 1) n.data = Arrays.copyOf(n.data, n.data.length / 2);
            if (how == 2) n.data = new byte[0];
            if (how == 3 && n.data.length > 0) {
                n.data = n.data.clone();
                n.data[random.nextInt(n.data.length)] ^= (byte) (1 << random.nextInt(8));
            }
            n.synced = true;
        }
        changes = new ArrayList<Change>();
        visible = new TreeMap<String, Node>(durable);
        dead = false;
        cutDone = false;
        cutAt = Integer.MAX_VALUE;
        failAt = Integer.MAX_VALUE;
        failFromThereOn = false;
        ops = 0;
    }

    private static void apply(Map<String, Node> names, Change c) {
        if (c.from != null && names.get(c.from) == c.node) names.remove(c.from);
        if (c.to != null) names.put(c.to, c.node);
    }

    private void change(Change c) {
        apply(visible, c);
        changes.add(c);
    }

    @Override
    public byte[] read(String path, long max) throws IOException {
        if (dead) throw new PowerCut();
        if (path.equals(unreadable)) throw new IOException("read error (test)");
        Node n = visible.get(path);
        if (n == null) throw new IOException("missing " + path);
        if (n.data.length > max) throw new IOException("too long " + path);
        return n.data.clone();
    }

    @Override
    public boolean exists(String path) {
        return visible.containsKey(path);
    }

    @Override
    public List<String> list(String dir) {
        List<String> out = new ArrayList<String>();
        for (String p : visible.keySet()) if (parent(p).equals(dir)) out.add(p.substring(dir.isEmpty() ? 0 : dir.length() + 1));
        return out;
    }

    @Override
    public void mkdirs(String dir) throws IOException {
        step();
        dirs.add(dir);
    }

    @Override
    public void write(String path, byte[] data) throws IOException {
        // Two steps, so a cut can land in the middle of the data.
        step();
        if (!dirs.contains(parent(path))) throw new IOException("no folder for " + path);
        Node n = visible.get(path);
        if (n == null) {
            n = new Node();
            change(new Change(null, path, n));
        }
        n.synced = false;
        n.data = Arrays.copyOf(data, data.length / 2);
        step();
        n.data = data.clone();
    }

    @Override
    public void sync(String path) throws IOException {
        step();
        visible.get(path).synced = true;
    }

    @Override
    public void rename(String from, String to) throws IOException {
        step();
        Node n = visible.get(from);
        if (n == null) throw new IOException("missing " + from);
        change(new Change(from, to, n));
        if (onRename != null) onRename.run();
    }

    @Override
    public void delete(String path) throws IOException {
        step();
        Node n = visible.get(path);
        if (n != null) change(new Change(path, null, n));
    }

    @Override
    public void syncDir(String dir) throws IOException {
        step();
        List<Change> rest = new ArrayList<Change>();
        for (Change c : changes) {
            if (c.touches(dir)) apply(durable, c);
            else rest.add(c);
        }
        changes = rest;
    }

    /** Test back door: damage a durable file, as a failing chip would. */
    void damage(String path) {
        Node n = visible.get(path);
        n.data = n.data.clone();
        n.data[n.data.length / 2] ^= 1;
    }
}
