package com.kalipso.kload;

import java.math.BigInteger;
import java.security.GeneralSecurityException;
import java.security.KeyFactory;
import java.security.PublicKey;
import java.security.Signature;
import java.security.interfaces.ECPublicKey;
import java.security.spec.X509EncodedKeySpec;
import java.util.Collections;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Set;

/**
 * The public keys a robot trusts, one laptop per line: {@code name hex-key}. Lines that start with
 * # are comments, and a key behind a # is shut out, also if another line still has it. Messages give line
 * numbers, not names, because they end up in logs. The file ships inside the installed app, so changing it takes a full install.
 */
public final class Keys {
    public static final String ALGORITHM = "SHA256withECDSA";
    private static final BigInteger P256_ORDER =
            new BigInteger("ffffffff00000000ffffffffffffffffbce6faada7179e84f3b9cac2fc632551", 16);

    private final Map<String, PublicKey> keys = new LinkedHashMap<String, PublicKey>();

    public static Keys parse(String text) throws GeneralSecurityException {
        Keys out = new Keys();
        // git keeps both sides of kload.keys, so a merge can bring a line back.
        Set<String> shut = new HashSet<String>();
        for (String raw : text.split("\n")) if (raw.trim().startsWith("#")) Collections.addAll(shut, raw.split("\\W+"));
        int number = 0;
        for (String raw : text.split("\n")) {
            number++;
            String line = raw.trim();
            if (line.isEmpty() || line.startsWith("#")) continue;
            String[] parts = line.split("\\s+");
            if (parts.length != 2) throw new GeneralSecurityException("line " + number + " is not a name and a key");
            if (shut.contains(parts[1])) continue;
            PublicKey key;
            try {
                key = KeyFactory.getInstance("EC").generatePublic(new X509EncodedKeySpec(Bytes.unhex(parts[1])));
            } catch (IllegalArgumentException e) {
                throw new GeneralSecurityException("the key on line " + number + " is not hex");
            }
            if (!(key instanceof ECPublicKey) || !P256_ORDER.equals(((ECPublicKey) key).getParams().getOrder())) {
                throw new GeneralSecurityException("the key on line " + number + " is not a P-256 key");
            }
            PublicKey same = out.keys.put(parts[0], key);
            if (same != null && !same.equals(key)) throw new GeneralSecurityException("line " + number + " uses a laptop name that an earlier line has");
        }
        return out;
    }

    public static String line(String name, PublicKey key) {
        return name + " " + Bytes.hex(key.getEncoded());
    }

    public boolean isEmpty() {
        return keys.isEmpty();
    }

    /** The name of the key that signed these bytes, or null. */
    String signer(byte[] data, int from, int length, byte[] signature) {
        for (Map.Entry<String, PublicKey> e : keys.entrySet()) {
            try {
                Signature s = Signature.getInstance(ALGORITHM);
                s.initVerify(e.getValue());
                s.update(data, from, length);
                if (s.verify(signature)) return e.getKey();
            } catch (GeneralSecurityException bad) {
                // A malformed signature. Try the next key, then refuse.
            } catch (RuntimeException bad) {
                // Some providers throw unchecked exceptions on malformed DER.
            }
        }
        return null;
    }
}
