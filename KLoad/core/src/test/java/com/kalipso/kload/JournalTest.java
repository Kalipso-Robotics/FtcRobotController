package com.kalipso.kload;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.FileOutputStream;
import java.nio.file.Files;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

public class JournalTest {
    @Rule
    public final TemporaryFolder tmp = new TemporaryFolder();

    private String text(String name) throws Exception {
        return new String(Files.readAllBytes(new File(tmp.getRoot(), name).toPath()), Bytes.UTF8);
    }

    @Test
    public void itStaysSmallAndKeepsTheNewestLines() throws Exception {
        Journal j = new Journal(tmp.getRoot());
        for (int i = 0; i < 3000; i++) j.note("line " + i + " with\nsome text to fill it up a little more, so that it has to rotate");
        assertTrue(text(Journal.NAME).contains("line 2999 with some"));
        assertTrue(new File(tmp.getRoot(), Journal.NAME).length() <= Journal.LIMIT + 400);
        assertTrue(new File(tmp.getRoot(), Journal.OLDER).length() <= Journal.LIMIT + 400);
        assertEquals(2, tmp.getRoot().list().length);
    }

    @Test
    public void aLineCutOffByAPowerLossDoesNotSpoilTheNext() throws Exception {
        new Journal(tmp.getRoot()).note("whole");
        FileOutputStream out = new FileOutputStream(new File(tmp.getRoot(), Journal.NAME), true);
        out.write("2026-01-01 half a li".getBytes(Bytes.UTF8));
        out.close();
        new Journal(tmp.getRoot()).note("after");
        String[] lines = text(Journal.NAME).split("\n");
        assertEquals(3, lines.length);
        assertTrue(lines[2].matches("\\d{4}-\\d\\d-\\d\\d \\d\\d:\\d\\d:\\d\\d\\.\\d{3}Z  after"));
    }

    @Test
    public void aFolderThatCannotBeWrittenIsNoProblem() throws Exception {
        File file = tmp.newFile();
        new Journal(new File(file, "kload")).note("nobody reads this");
        assertTrue(new File(tmp.getRoot(), "x/" + Journal.NAME).mkdirs());
        new Journal(new File(tmp.getRoot(), "x")).note("nor this");
        new Journal(null).note(null);
        assertFalse(new File(file, "kload").exists());
    }
}
