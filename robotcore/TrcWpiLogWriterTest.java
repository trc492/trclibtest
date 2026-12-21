/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package trclib.robotcore;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.File;
import java.io.IOException;
import java.nio.file.Path;

/**
 * This class implements JUnit tests for TrcWpiLogWriter. The files are read back with WpiLogTestReader, written from
 * the WPILib data log format specification independent of the writer's code.
 */
public class TrcWpiLogWriterTest
{
    @TempDir
    Path tempDir;

    /**
     * Verifies the file header and the entry start records: IDs from 1, names, types and metadata.
     */
    @Test
    public void testHeaderAndEntries() throws IOException
    {
        File file = tempDir.resolve("entries.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath());

        assertTrue(writer.open("TRC test"));
        assertTrue(writer.isOpen());
        assertEquals(1, writer.startEntry("A/rpm", TrcWpiLogWriter.TYPE_DOUBLE, "{\"unit\":\"rpm\"}", 0));
        assertEquals(2, writer.startEntry("A/on", TrcWpiLogWriter.TYPE_BOOLEAN, "", 0));
        assertEquals(3, writer.startEntry("A/state", TrcWpiLogWriter.TYPE_STRING, "", 0));
        writer.close();
        assertFalse(writer.isOpen());

        WpiLogTestReader log = new WpiLogTestReader(file);
        assertEquals(0x0100, log.version, "version 1.0");
        assertEquals("TRC test", log.extraHeader);
        assertEquals(3, log.entries.size());
        assertEquals("double", log.entries.get("A/rpm").type);
        assertEquals("{\"unit\":\"rpm\"}", log.entries.get("A/rpm").metadata);
        assertEquals("boolean", log.entries.get("A/on").type);
        assertEquals("string", log.entries.get("A/state").type);
        assertEquals("", log.entries.get("A/state").metadata);
    }   //testHeaderAndEntries

    /**
     * Verifies the values and timestamps of every value type.
     */
    @Test
    public void testAllTypes() throws IOException
    {
        File file = tempDir.resolve("types.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath());

        writer.open("TRC test");
        int d = writer.startEntry("d", TrcWpiLogWriter.TYPE_DOUBLE, "", 10);
        int b = writer.startEntry("b", TrcWpiLogWriter.TYPE_BOOLEAN, "", 10);
        int s = writer.startEntry("s", TrcWpiLogWriter.TYPE_STRING, "", 10);
        int a = writer.startEntry("a", TrcWpiLogWriter.TYPE_DOUBLE_ARRAY, "", 10);
        writer.appendDouble(d, 100, 1.25);
        writer.appendDouble(d, 200, -3.5);
        writer.appendBoolean(b, 150, true);
        writer.appendBoolean(b, 250, false);
        writer.appendString(s, 300, "Shooting");
        // Only the first count values of the array are written.
        writer.appendDoubles(a, 400, new double[] {1.0, 2.0, 3.0, 99.0}, 3);
        writer.close();

        WpiLogTestReader log = new WpiLogTestReader(file);
        WpiLogTestReader.Entry dEntry = log.entries.get("d");
        assertEquals(2, dEntry.payloads.size());
        assertEquals(1.25, dEntry.getDouble(0), 0.0);
        assertEquals(-3.5, dEntry.getDouble(1), 0.0);
        assertEquals(100L, dEntry.timestamps.get(0));
        assertEquals(200L, dEntry.timestamps.get(1));
        WpiLogTestReader.Entry bEntry = log.entries.get("b");
        assertArrayEquals(new byte[] {1}, bEntry.payloads.get(0));
        assertArrayEquals(new byte[] {0}, bEntry.payloads.get(1));
        assertEquals("Shooting", log.entries.get("s").getString(0));
        assertEquals(300L, log.entries.get("s").timestamps.get(0));
        assertArrayEquals(new double[] {1.0, 2.0, 3.0}, log.entries.get("a").getDoubles(0), 0.0);
    }   //testAllTypes

    /**
     * Verifies that a struct schema is written once, as an entry "/.schema/struct:<name>" of type "structschema"
     * holding the schema text.
     */
    @Test
    public void testStructSchemaOnce() throws IOException
    {
        File file = tempDir.resolve("schema.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath());

        writer.open("TRC test");
        writer.addStructSchema("Translation2d", "double x;double y", 0);
        writer.addStructSchema("Translation2d", "double x;double y", 5);
        writer.close();

        WpiLogTestReader log = new WpiLogTestReader(file);
        WpiLogTestReader.Entry schema = log.entries.get("/.schema/struct:Translation2d");
        assertEquals(1, log.entries.size());
        assertEquals("structschema", schema.type);
        assertEquals(1, schema.payloads.size(), "schema written once");
        assertEquals("double x;double y", schema.getString(0));
    }   //testStructSchemaOnce

    /**
     * Verifies that entries can be started after other entries have data (the format allows start records anywhere).
     */
    @Test
    public void testEntryStartedMidFile() throws IOException
    {
        File file = tempDir.resolve("midfile.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath());

        writer.open("TRC test");
        int first = writer.startEntry("first", TrcWpiLogWriter.TYPE_DOUBLE, "", 0);
        writer.appendDouble(first, 10, 1.0);
        int second = writer.startEntry("second", TrcWpiLogWriter.TYPE_DOUBLE, "", 20);
        writer.appendDouble(second, 30, 2.0);
        writer.appendDouble(first, 40, 3.0);
        writer.close();

        WpiLogTestReader log = new WpiLogTestReader(file);
        assertEquals(2, log.entries.get("first").payloads.size());
        assertEquals(3.0, log.entries.get("first").getDouble(1), 0.0);
        assertEquals(2.0, log.entries.get("second").getDouble(0), 0.0);
        assertTrue(log.entries.get("second").startRecordIndex > log.entries.get("first").startRecordIndex);
    }   //testEntryStartedMidFile

    /**
     * Verifies that a long recording grows the buffer without losing records (flush period longer than the run).
     */
    @Test
    public void testBufferGrowth() throws IOException
    {
        File file = tempDir.resolve("growth.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath(), 10.0);
        int numRecords = 40000;

        writer.open("TRC test");
        int id = writer.startEntry("x", TrcWpiLogWriter.TYPE_DOUBLE, "", 0);
        for (int i = 0; i < numRecords; i++)
        {
            writer.appendDouble(id, i, i);
        }
        writer.close();

        WpiLogTestReader.Entry entry = new WpiLogTestReader(file).entries.get("x");
        assertEquals(numRecords, entry.payloads.size());
        assertEquals(numRecords - 1.0, entry.getDouble(numRecords - 1), 0.0);
    }   //testBufferGrowth

    /**
     * Verifies that the writer thread writes the data within the flush period, without close (crash safety).
     */
    @Test
    public void testFlushWithoutClose() throws Exception
    {
        File file = tempDir.resolve("flush.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath(), 0.05);

        writer.open("TRC test");
        int id = writer.startEntry("x", TrcWpiLogWriter.TYPE_DOUBLE, "", 0);
        for (int i = 0; i < 100; i++)
        {
            writer.appendDouble(id, i, i);
        }
        Thread.sleep(300);

        assertEquals(100, new WpiLogTestReader(file).entries.get("x").payloads.size(), "records on disk before close");
        writer.close();
    }   //testFlushWithoutClose

    /**
     * Verifies the open and close rules: open only once, nothing written after close, closing twice has no effect,
     * and no entry can be started after close.
     */
    @Test
    public void testOpenAndCloseRules() throws IOException
    {
        File file = tempDir.resolve("rules.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath());

        writer.open("TRC test");
        assertThrows(IllegalStateException.class, () -> writer.open("again"));
        int id = writer.startEntry("x", TrcWpiLogWriter.TYPE_DOUBLE, "", 0);
        writer.appendDouble(id, 1, 1.0);
        writer.close();
        long size = file.length();
        writer.appendDouble(id, 2, 2.0);
        assertEquals(0, writer.startEntry("y", TrcWpiLogWriter.TYPE_DOUBLE, "", 3));
        writer.close();

        assertEquals(size, file.length(), "nothing written after close");
        assertEquals(1, new WpiLogTestReader(file).entries.get("x").payloads.size(), "only the first value");
    }   //testOpenAndCloseRules

    /**
     * Verifies that a writer closed before it was opened stays unusable: open throws and no file is created.
     */
    @Test
    public void testCloseBeforeOpen()
    {
        File file = tempDir.resolve("never.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath());

        writer.close();
        assertFalse(writer.isOpen());
        assertThrows(IllegalStateException.class, () -> writer.open("TRC test"));
        assertEquals(0, writer.startEntry("x", TrcWpiLogWriter.TYPE_DOUBLE, "", 0));
        assertFalse(file.exists(), "no file created");
    }   //testCloseBeforeOpen

    /**
     * Verifies that a file that can't be created doesn't throw: open returns false and the writer drops the data.
     */
    @Test
    public void testUnwritablePath()
    {
        File file = tempDir.resolve("no_such_folder").resolve("x.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath());

        assertFalse(writer.open("TRC test"));
        assertFalse(writer.isOpen());
        assertEquals(0, writer.startEntry("x", TrcWpiLogWriter.TYPE_DOUBLE, "", 0));
        writer.appendDouble(1, 1, 1.0);
        writer.close();
        assertFalse(file.exists());
    }   //testUnwritablePath

    /**
     * Verifies that the flush period must be greater than zero.
     */
    @Test
    public void testInvalidFlushPeriod()
    {
        assertThrows(IllegalArgumentException.class, () -> new TrcWpiLogWriter("test", "x.wpilog", 0.0));
    }   //testInvalidFlushPeriod

}   //class TrcWpiLogWriterTest
