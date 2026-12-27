package com.kalipso.kload;

import static org.junit.Assert.*;

import org.junit.Before;
import org.junit.Test;

/** Independent check: every order of hot load and normal install. An install restarts the app. */
public class OrderTest {
    private final Rig rig = new Rig();
    private final SimFs shared = new SimFs();
    private Desk desk;

    @Before public void first() throws Exception { start(); }

    /** One look by the robot, and the app restart it may ask for. */
    private void look() throws Exception {
        desk.poll(false);
        if (!rig.restartDue) return;
        rig.boot();
        desk = new Desk(shared, rig.engine);
        desk.open();
    }

    private void start() throws Exception {
        rig.boot();
        desk = new Desk(shared, rig.engine);
        look();
    }

    private void install(String apk) throws Exception {
        rig.install(apk);
        start();
    }

    private String hand(byte[] raw, String app) throws Exception {
        String id = Bundle.idOf(raw);
        shared.write("upload/" + id, raw);
        shared.rename("upload/" + id, "inbox/" + Desk.inboxName(id, app));
        return id;
    }

    private String answer(String id) throws Exception { return new String(shared.read("answers/" + id, 9999), Bytes.UTF8); }

    @Test public void hotThenNewInstall() throws Exception {
        hand(rig.bundle(1, Rig.GOOD), rig.app); look(); rig.confirm();
        install("new");
        assertEquals("base", rig.loaded);
        for (int i = 0; i < 5; i++) { start(); assertEquals("base", rig.loaded); }
    }

    @Test public void waitingThenNewInstall() throws Exception {
        hand(rig.bundle(1, Rig.GOOD), rig.app);
        rig.engine.accept(rig.bundle(2, Rig.GOOD)); // pending
        install("new");
        assertEquals("base", rig.loaded);
        for (int i = 0; i < 5; i++) { start(); assertEquals("base", rig.loaded); }
    }

    @Test public void hotRightAfterInstallUsingTheOldStatus() throws Exception {
        String before = rig.app;
        rig.install("new");   // installed, not started yet
        String id = hand(rig.bundle(1, Rig.GOOD), before); // the laptop read the old status
        start();
        assertEquals("base", rig.loaded);
        assertTrue(answer(id), answer(id).contains("installed again"));
    }

    @Test public void backToTheFirstApkAfterAnother() throws Exception {
        String a = rig.app;
        hand(rig.bundle(1, Rig.GOOD), a); look(); rig.confirm();
        install("other");
        rig.install("back"); rig.app = a; start();
        assertEquals("base", rig.loaded);
    }

    /** The same APK file installed again, for example a saved match APK. */
    @Test public void sameApkInstalledAgainMustRunTheInstalledCodeOrSaySo() throws Exception {
        hand(rig.bundle(1, Rig.GOOD), rig.app); look(); rig.confirm();
        int hot = rig.hotTells;
        start();
        assertTrue("old hot code won over a newer install and nobody was told",
                rig.loaded.equals("base") || rig.hotTells > hot);
    }

    @Test public void sameApkWhileABundleWaitsMustRunTheInstalledCodeOrSaySo() throws Exception {
        rig.engine.accept(rig.bundle(1, Rig.GOOD));
        int hot = rig.hotTells;
        start();
        assertTrue("waiting hot code won over a newer install and nobody was told",
                rig.loaded.equals("base") || rig.hotTells > hot);
    }

    /** Power lost at every write of the first start after an install, then again. */
    @Test public void installSurvivesPowerCuts() throws Exception {
        int real = 0;
        for (SimFs.Loss loss : new SimFs.Loss[]{SimFs.Loss.LOSE_ALL, SimFs.Loss.KEEP_ALL, SimFs.Loss.HALF_DATA, SimFs.Loss.RANDOM})
        for (int cut = 0; cut < 12; cut++) {
            Rig r = new Rig().boot();
            r.deploy(1, Rig.GOOD); r.engine.accept(r.bundle(2, Rig.GOOD));
            r.fs.restart(SimFs.Loss.KEEP_ALL, null);
            r.install("new");
            r.fs.cutAt = cut;
            try { r.boot(); } catch (SimFs.PowerCut e) { real++; }
            r.fs.restart(loss, new java.util.Random(cut));
            r.boot();
            assertEquals("cut " + cut + " " + loss, "base", r.loaded);
        }
        System.out.println("COUNT cuts at the first start after an install: " + real);
    }

    /** Storage gives errors at the first start after an install. */
    @Test public void installSurvivesStorageErrors() throws Exception {
        for (int f = 0; f < 2; f++) for (int at = 0; at < 12; at++) {
            Rig r = new Rig().boot();
            r.deploy(1, Rig.GOOD); r.engine.accept(r.bundle(2, Rig.GOOD));
            r.fs.restart(SimFs.Loss.KEEP_ALL, null);
            r.install("new");
            r.fs.failAt = at; r.fs.failFromThereOn = f == 1;
            r.boot(); assertEquals("base", r.loaded);
            r.fs.restart(SimFs.Loss.KEEP_ALL, null); r.boot();
            assertEquals("base", r.loaded);
        }
    }
}
