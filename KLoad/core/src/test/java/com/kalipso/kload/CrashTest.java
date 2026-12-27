package com.kalipso.kload;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Random;
import org.junit.Test;

/** Cuts the power before every storage operation of the real engine, then checks what comes back. */
public class CrashTest {
    private static final SimFs.Loss[] FIXED = {SimFs.Loss.LOSE_ALL, SimFs.Loss.KEEP_ALL,
            SimFs.Loss.NAMES_WITHOUT_DATA, SimFs.Loss.HALF_DATA};

    /** One session: a good deploy that is confirmed, then a second one of the given kind. */
    private static void session(Rig r, int second) throws Refused {
        r.boot();
        r.deploy(1, Rig.GOOD);
        r.engine.accept(r.bundle(2, second));
        r.tick();
        r.confirm();
        // And one start on top, because starts write too.
        r.boot();
    }

    private static void check(Rig r, String where, int second) {
        String one = null, two = null;
        for (String id : r.signedByUs) {
            if (r.behaviour.get(id) != Rig.GOOD) continue;
            if (one == null) one = id;
            else two = id;
        }
        r.boot();
        String first = r.loaded;
        assertTrue(where, first.equals("base") || first.equals(one) || first.equals(two) || first.equals("none"));
        r.checkConfirmedCodeStays(where);
        if (!r.everGood.isEmpty()) assertTrue(where + ": lost confirmed code", !first.equals("base"));
        // The machine must be usable: a newer deploy works straight away.
        try {
            assertEquals(where, r.deploy(100, Rig.GOOD), r.loaded);
        } catch (Refused e) {
            throw new AssertionError(where + ": stuck after the cut: " + e.getMessage());
        }
        if (second != Rig.GOOD) {
            for (String id : r.loads.keySet()) {
                if (r.behaviour.get(id) != Rig.GOOD) assertTrue(where + ": broken code ran too often", r.loads.get(id) <= 2);
            }
        }
    }

    private static void bootThroughAppDeaths(Rig r, SimFs.Loss loss, Random random) {
        for (int i = 0; i < 5; i++) {
            r.fs.restart(loss, random);
            try {
                r.boot();
                r.fs.restart(loss, random);
                return;
            } catch (SimFs.PowerCut again) {
                // The app died loading it. Android starts it again.
            }
        }
        throw new AssertionError("restart loop");
    }

    @Test
    public void aPowerCutAtEveryStep() throws Exception {
        int cases = 0, real = 0;
        for (int second : new int[]{Rig.GOOD, Rig.THROWS, Rig.KILLS_APP}) {
            for (int cut = 0; ; cut++) {
                boolean cutHappened = false;
                for (int variant = 0; variant < FIXED.length + 20; variant++) {
                    Rig r = new Rig();
                    r.fs.cutAt = cut;
                    Random random = new Random(cut * 1000L + variant);
                    SimFs.Loss loss = variant < FIXED.length ? FIXED[variant] : SimFs.Loss.RANDOM;
                    try {
                        session(r, second);
                    } catch (SimFs.PowerCut e) {
                        // Code that kills the app ends the session too. That is not a power cut.
                        if (r.fs.cutDone) {
                            cutHappened = true;
                            real++;
                        }
                    }
                    String where = "second=" + second + " cut=" + cut + " " + loss + " " + variant;
                    bootThroughAppDeaths(r, loss, random);
                    check(r, where, second);
                    cases++;
                }
                if (!cutHappened) break;
            }
        }
        System.out.println("COUNT single power cuts: " + real + " (and " + (cases - real) + " runs that ended before the cut)");
    }

    @Test
    public void aSecondPowerCutDuringRecovery() throws Exception {
        int cases = 0, both = 0;
        for (int cut = 0; cut < 80; cut++) {
            for (int again = 0; again < 25; again++) {
                for (int variant = 0; variant < FIXED.length + 4; variant++) {
                    Rig r = new Rig();
                    r.fs.cutAt = cut;
                    Random random = new Random(cut * 100000L + again * 100 + variant);
                    SimFs.Loss loss = variant < FIXED.length ? FIXED[variant] : SimFs.Loss.RANDOM;
                    try {
                        session(r, Rig.GOOD);
                    } catch (SimFs.PowerCut e) {
                        // Expected.
                    }
                    boolean first = r.fs.cutDone;
                    r.fs.restart(loss, random);
                    r.fs.cutAt = again;
                    try {
                        r.boot();
                    } catch (SimFs.PowerCut e) {
                        // Expected.
                    }
                    if (first && r.fs.cutDone) both++;
                    r.fs.restart(loss, random);
                    check(r, "cut=" + cut + " again=" + again + " " + loss + " " + variant, Rig.GOOD);
                    cases++;
                }
            }
        }
        System.out.println("COUNT double power cuts: " + both + " (and " + (cases - both) + " runs with one cut or none)");
    }

    /** Long random lives: deploys, bad deploys, OpModes, installs and cuts in any order. */
    @Test
    public void randomLives() throws Exception {
        long seed = Long.getLong("kload.seed", System.nanoTime());
        int lives = Integer.getInteger("kload.lives", 600);
        System.out.println("SEED " + seed + " (repeat with -Dkload.seed=" + seed + ")");
        Random random = new Random(seed);
        long steps = 0;
        int cuts = 0;
        for (int life = 0; life < lives; life++) {
            Rig r = new Rig().boot();
            long build = 1;
            long highestAnswered = 0;
            byte[] old = null;
            String log = "seed=" + seed + " life=" + life;
            for (int step = 0; step < 60; step++, steps++) {
                try {
                    if (random.nextInt(4) == 0) r.fs.cutAt = r.fs.ops + random.nextInt(12);
                    switch (random.nextInt(9)) {
                        case 0:
                        case 1:
                        case 2: {
                            byte[] raw = r.bundle(++build, random.nextInt(3) == 0 ? 1 + random.nextInt(2) : Rig.GOOD);
                            r.engine.accept(raw);
                            highestAnswered = build;
                            old = raw;
                            break;
                        }
                        case 3:
                            r.opModeActive = !r.opModeActive;
                            break;
                        case 4:
                            if (old != null) {
                                String id = Bundle.idOf(old);
                                if (!r.engine.known().contains(id)) {
                                    try {
                                        r.engine.accept(old);
                                        throw new AssertionError(log + ": replay accepted");
                                    } catch (Refused expected) {
                                        // Good.
                                    }
                                }
                            }
                            break;
                        case 5: {
                            byte[] raw = r.bundle(++build, Rig.GOOD).clone();
                            raw[random.nextInt(raw.length)] ^= (byte) (1 << random.nextInt(8));
                            try {
                                r.engine.accept(raw);
                                throw new AssertionError(log + ": damaged bundle accepted");
                            } catch (Refused expected) {
                                // Good.
                            }
                            break;
                        }
                        case 6:
                            r.confirm();
                            break;
                        case 7:
                            if (random.nextInt(4) == 0) {
                                r.install(step + " " + life);
                            }
                            r.fs.restart(SimFs.Loss.RANDOM, random);
                            r.boot();
                            break;
                        default:
                            r.tick();
                    }
                } catch (SimFs.PowerCut e) {
                    cuts++;
                    int starts = 0;
                    while (true) {
                        r.fs.restart(SimFs.Loss.RANDOM, random);
                        if (random.nextInt(3) == 0) r.fs.cutAt = random.nextInt(10);
                        try {
                            r.boot();
                            break;
                        } catch (SimFs.PowerCut again) {
                            cuts++;
                            if (++starts > 60) throw new AssertionError(log + ": restart loop");
                        }
                    }
                }
                assertEquals(log, r.engine.running(), r.loaded);
                r.checkConfirmedCodeStays(log);
                if (!r.everGood.isEmpty()) assertTrue(log + ": lost confirmed code", !r.loaded.equals("base"));
                assertTrue(log + ": forgot build " + highestAnswered, r.engine.highest() >= highestAnswered);
                for (String id : r.loads.keySet()) {
                    if (r.behaviour.get(id) != Rig.GOOD) assertTrue(log + ": broken code ran " + r.loads.get(id), r.loads.get(id) <= 2);
                }
            }
        }
        System.out.println("COUNT random lives: " + lives + ", steps: " + steps + ", power cuts: " + cuts);
    }
}
