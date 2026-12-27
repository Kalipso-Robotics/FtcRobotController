package com.kalipso.kload;

import java.io.ByteArrayOutputStream;
import java.security.GeneralSecurityException;
import java.security.PrivateKey;
import java.security.Signature;
import java.util.Arrays;
import java.util.Collections;
import java.util.Map;
import java.util.TreeMap;

/**
 * One signed deploy in one file.
 *
 * <pre>
 * "KLOAD1\n" | u32 manifest length | manifest | u16 signature length | signature | file contents
 *
 * build 1798142355000        a counter that only goes up
 * libs  64 hex digits        the libraries this code was compiled against
 * note  free text            shown to people, never trusted
 * file  sha256 size name     once per file, sorted by name
 * </pre>
 *
 * The signature covers everything before it. Each file's hash is in the manifest, so it is covered
 * too. A bundle has exactly one valid encoding, and its id is the SHA-256 of the manifest.
 */
public final class Bundle {
    private static final byte[] MAGIC = "KLOAD1\n".getBytes(Bytes.UTF8);
    private static final int MAX_MANIFEST = 64 * 1024;
    /** Larger than any TeamCode, small enough to hold in a Control Hub's memory. */
    public static final int MAX_SIZE = 32 * 1024 * 1024;

    public final String id;
    public final long build;
    public final String libs;
    public final String note;
    /** The trusted key that signed this. */
    public final String signer;
    private final Map<String, byte[]> files;

    private Bundle(String id, long build, String libs, String note, String signer, Map<String, byte[]> files) {
        this.id = id;
        this.build = build;
        this.libs = libs;
        this.note = note;
        this.signer = signer;
        this.files = Collections.unmodifiableMap(files);
    }

    public Map<String, byte[]> files() {
        return files;
    }

    public static byte[] sign(long build, String libs, String note, Map<String, byte[]> files, PrivateKey key)
            throws GeneralSecurityException {
        byte[] manifest = manifest(build, libs, note, files);
        if (manifest.length > MAX_MANIFEST) throw new IllegalArgumentException("too many files");
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        put(out, MAGIC);
        put(out, new byte[]{(byte) (manifest.length >> 24), (byte) (manifest.length >> 16),
                (byte) (manifest.length >> 8), (byte) manifest.length});
        put(out, manifest);
        Signature s = Signature.getInstance(Keys.ALGORITHM);
        s.initSign(key);
        s.update(out.toByteArray());
        byte[] sig = s.sign();
        put(out, new byte[]{(byte) (sig.length >> 8), (byte) sig.length});
        put(out, sig);
        for (byte[] body : new TreeMap<String, byte[]>(files).values()) put(out, body);
        if (out.size() > MAX_SIZE) throw new IllegalArgumentException("bundle is over " + MAX_SIZE + " bytes");
        return out.toByteArray();
    }

    private static void put(ByteArrayOutputStream out, byte[] b) {
        out.write(b, 0, b.length);
    }

    private static byte[] manifest(long build, String libs, String note, Map<String, byte[]> files) {
        if (build <= 0) throw new IllegalArgumentException("build must be positive");
        if (!Bytes.isSha256(libs)) throw new IllegalArgumentException("libs must be a sha-256");
        if (files.isEmpty()) throw new IllegalArgumentException("no files");
        StringBuilder m = new StringBuilder();
        m.append("build ").append(build).append('\n');
        m.append("libs ").append(libs).append('\n');
        m.append("note ").append(Bytes.oneLine(note)).append('\n');
        for (Map.Entry<String, byte[]> f : new TreeMap<String, byte[]>(files).entrySet()) {
            if (!goodName(f.getKey())) throw new IllegalArgumentException("bad file name " + f.getKey());
            m.append("file ").append(Bytes.sha256(f.getValue())).append(' ')
                    .append(f.getValue().length).append(' ').append(f.getKey()).append('\n');
        }
        return m.toString().getBytes(Bytes.UTF8);
    }

    /** Letters, digits, dot, dash and underscore, not starting with a dot. So no folders and no "..". */
    static boolean goodName(String name) {
        if (name.isEmpty() || name.length() > 64 || name.charAt(0) == '.') return false;
        for (int i = 0; i < name.length(); i++) {
            char c = name.charAt(i);
            if (!(c >= 'a' && c <= 'z' || c >= 'A' && c <= 'Z' || c >= '0' && c <= '9'
                    || c == '.' || c == '-' || c == '_')) return false;
        }
        return true;
    }

    /** Checks every byte, then returns the bundle. Nothing from a file that fails is ever returned. */
    public static Bundle open(byte[] raw, Keys keys) throws Refused {
        return parse(raw, keys);
    }

    private static Bundle parse(byte[] raw, Keys keys) throws Refused {
        if (raw.length > MAX_SIZE) throw new Refused("the bundle is over " + MAX_SIZE + " bytes");
        int at = MAGIC.length;
        if (raw.length < at + 4 || !Arrays.equals(Arrays.copyOf(raw, at), MAGIC)) {
            throw new Refused("this is not a K Load bundle, or the upload was cut off");
        }
        long size = (raw[at] & 255L) << 24 | (raw[at + 1] & 255) << 16 | (raw[at + 2] & 255) << 8 | raw[at + 3] & 255;
        at += 4;
        if (size > MAX_MANIFEST || raw.length < at + size + 2) throw new Refused("the upload was cut off");
        int manifestAt = at;
        int manifestSize = (int) size;
        at += manifestSize;
        int signed = at;
        int sigSize = (raw[at] & 255) << 8 | raw[at + 1] & 255;
        at += 2;
        if (raw.length < at + sigSize) throw new Refused("the upload was cut off");
        String signer = keys.signer(raw, 0, signed, Arrays.copyOfRange(raw, at, at + sigSize));
        if (signer == null) throw new Refused("this robot does not trust this laptop yet. Do a normal install from it, and commit kload.keys so the next install from another laptop keeps it");
        at += sigSize;

        // The manifest is now known to be ours. It is still parsed strictly.
        byte[] manifest = Arrays.copyOfRange(raw, manifestAt, signed);
        try {
            String[] lines = new String(manifest, Bytes.UTF8).split("\n");
            long build = Long.parseLong(after("build ", lines[0]));
            String libs = after("libs ", lines[1]);
            String note = after("note ", lines[2]);
            Map<String, byte[]> files = new TreeMap<String, byte[]>();
            for (int i = 3; i < lines.length; i++) {
                String[] f = after("file ", lines[i]).split(" ");
                int length = Integer.parseInt(f[1]);
                if (length < 0 || raw.length - at < length) throw new Refused("the upload was cut off");
                if (!Bytes.sha256(raw, at, length).equals(f[0])) throw new Refused("file " + f[2] + " is damaged");
                files.put(f[2], Arrays.copyOfRange(raw, at, at + length));
                at += length;
            }
            if (at != raw.length) throw new Refused("there are extra bytes after the last file");
            if (!Arrays.equals(manifest, manifest(build, libs, note, files))) {
                throw new Refused("the manifest is not in the standard form");
            }
            return new Bundle(Bytes.sha256(manifest), build, libs, note, signer, files);
        } catch (RuntimeException e) {
            throw new Refused("the manifest is malformed");
        }
    }

    private static String after(String prefix, String line) {
        if (!line.startsWith(prefix)) throw new IllegalArgumentException(line);
        return line.substring(prefix.length());
    }

    /** The id of a freshly signed bundle, for the laptop side. */
    public static String idOf(byte[] signed) {
        int at = MAGIC.length;
        int size = (signed[at] & 255) << 24 | (signed[at + 1] & 255) << 16 | (signed[at + 2] & 255) << 8
                | signed[at + 3] & 255;
        return Bytes.sha256(signed, at + 4, size);
    }

}
