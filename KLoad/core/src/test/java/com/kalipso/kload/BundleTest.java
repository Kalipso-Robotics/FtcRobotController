package com.kalipso.kload;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.security.KeyPair;
import java.security.KeyPairGenerator;
import java.security.spec.ECGenParameterSpec;
import java.util.Arrays;
import java.util.TreeMap;
import org.junit.Test;

public class BundleTest {
    private final Rig rig = new Rig();
    private final byte[] good = rig.bundle(7, Rig.GOOD);

    private void bad(String what, byte[] raw) {
        try {
            Bundle.open(raw, rig.keys);
            fail(what + " was accepted");
        } catch (Refused expected) {
            // Good. Any other exception fails the test.
        }
    }

    @Test
    public void aGoodBundleOpens() throws Exception {
        Bundle b = Bundle.open(good, rig.keys);
        assertEquals(7, b.build);
        assertEquals("laptop", b.signer);
        assertEquals(Bundle.idOf(good), b.id);
        assertEquals("code 7", new String(b.files().get("code.jar"), Bytes.UTF8));
    }

    @Test
    public void everyTruncationIsRefused() {
        for (int n = 0; n < good.length; n++) bad("cut at " + n, Arrays.copyOf(good, n));
        System.out.println("COUNT truncations refused: " + good.length);
    }

    @Test
    public void everyBitFlipIsRefusedOrHarmless() {
        // A flip inside the signature could in theory give another valid signature. It never does here,
        // and even then the signed content would be the same.
        for (int i = 0; i < good.length; i++) {
            for (int bit = 0; bit < 8; bit++) {
                byte[] raw = good.clone();
                raw[i] ^= (byte) (1 << bit);
                bad("flip " + i + "." + bit, raw);
            }
        }
        System.out.println("COUNT bit flips refused: " + good.length * 8);
    }

    @Test
    public void extraBytesAreRefused() {
        bad("one extra byte", Arrays.copyOf(good, good.length + 1));
    }

    @Test
    public void aStrangersKeyIsRefused() {
        bad("stranger", rig.bundle(8, Rig.GOOD, Rig.LIBS, Rig.STRANGER));
    }

    @Test
    public void theAllZeroSignatureIsRefused() {
        // CVE-2022-21449: some Java versions accepted r = s = 0 for any message.
        int manifest = (good[7] & 255) << 24 | (good[8] & 255) << 16 | (good[9] & 255) << 8 | good[10] & 255;
        int at = 11 + manifest;
        int sig = (good[at] & 255) << 8 | good[at + 1] & 255;
        byte[] zero = {0x30, 6, 2, 1, 0, 2, 1, 0};
        byte[] raw = new byte[good.length - sig + zero.length];
        System.arraycopy(good, 0, raw, 0, at);
        raw[at + 1] = (byte) zero.length;
        System.arraycopy(zero, 0, raw, at + 2, zero.length);
        System.arraycopy(good, at + 2 + sig, raw, at + 2 + zero.length, good.length - at - 2 - sig);
        bad("zero signature", raw);
    }

    @Test
    public void namesCannotLeaveTheirFolder() throws Exception {
        for (String name : new String[]{"../state", "/etc/x", "a/b", "..", ".hidden", "", "a\nb", "a b"}) {
            TreeMap<String, byte[]> files = new TreeMap<String, byte[]>();
            files.put(name, new byte[1]);
            try {
                Bundle.sign(1, Rig.LIBS, "", files, Rig.KEY.getPrivate());
                fail("signed " + name);
            } catch (IllegalArgumentException expected) {
                assertFalse(Bundle.goodName(name));
            }
        }
        assertTrue(Bundle.goodName("classes.dex"));
    }

    @Test
    public void onlyP256KeysAreTrusted() throws Exception {
        KeyPairGenerator g = KeyPairGenerator.getInstance("EC");
        g.initialize(new ECGenParameterSpec("secp384r1"));
        KeyPair other = g.generateKeyPair();
        try {
            Keys.parse(Keys.line("big", other.getPublic()));
            fail();
        } catch (java.security.GeneralSecurityException expected) {
            assertTrue(expected.getMessage().contains("P-256"));
        }
    }

    @Test
    public void aRobotWithNoKeysTrustsNobody() throws Exception {
        try {
            Bundle.open(good, Keys.parse("# nothing yet\n"));
            fail();
        } catch (Refused expected) {
            assertTrue(expected.getMessage().contains("does not trust this laptop"));
        }
    }
}
