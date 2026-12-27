package com.kalipso.kload.cli;

import java.io.ByteArrayInputStream;
import java.io.DataInputStream;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** The few parts of a compiled class that say which other classes it may touch, and how. */
final class ClassFile {
    static final int PUBLIC = 1, PRIVATE = 2, PROTECTED = 4, STATIC = 8;
    final String name;
    /** Null for java.lang.Object. */
    final String parent;
    final int access;
    /** Its own fields and methods, name and type together, with their access flags. */
    final Map<String, Integer> members = new HashMap<>();
    /** What its code uses: the class, and the member or null for the class itself. */
    final List<String[]> uses = new ArrayList<>();

    ClassFile(byte[] data) throws IOException {
        DataInputStream in = new DataInputStream(new ByteArrayInputStream(data));
        if (in.readInt() != 0xCAFEBABE) throw new IOException("not a class file");
        in.readInt();
        int n = in.readUnsignedShort();
        int[] kind = new int[n], a = new int[n], b = new int[n];
        String[] text = new String[n];
        for (int i = 1; i < n; i++) {
            kind[i] = in.readUnsignedByte();
            switch (kind[i]) {
                case 1: text[i] = in.readUTF(); break;
                case 3: case 4: in.readInt(); break;
                case 5: case 6: in.readLong(); i++; break; // These take two places.
                case 7: case 8: case 16: case 19: case 20: a[i] = in.readUnsignedShort(); break;
                case 9: case 10: case 11: case 12: case 17: case 18: a[i] = in.readUnsignedShort(); b[i] = in.readUnsignedShort(); break;
                case 15: in.readUnsignedByte(); in.readUnsignedShort(); break;
                default: throw new IOException("a class file has an unknown part, " + kind[i]);
            }
        }
        for (int i = 1; i < n; i++) {
            if (kind[i] == 7) uses.add(new String[]{element(text[a[i]]), null});
            if (kind[i] >= 9 && kind[i] <= 11) uses.add(new String[]{element(text[a[a[i]]]), text[a[b[i]]] + text[b[b[i]]]});
        }
        access = in.readUnsignedShort();
        name = text[a[in.readUnsignedShort()]];
        int up = in.readUnsignedShort();
        parent = up == 0 ? null : text[a[up]];
        for (int i = in.readUnsignedShort(); i > 0; i--) in.readUnsignedShort();
        for (int part = 0; part < 2; part++) { // Fields, then methods.
            for (int i = in.readUnsignedShort(); i > 0; i--) {
                int flags = in.readUnsignedShort();
                members.put(text[in.readUnsignedShort()] + text[in.readUnsignedShort()], flags);
                for (int j = in.readUnsignedShort(); j > 0; j--) {
                    in.readUnsignedShort();
                    in.skipBytes(in.readInt());
                }
            }
        }
    }

    /** The class an array is made of. */
    private static String element(String type) {
        return type.startsWith("[") ? type.replaceAll("^\\[+L?|;$", "") : type;
    }
}
