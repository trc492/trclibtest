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
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import trclib.timer.TrcTimer;

/**
 * This class implements JUnit tests for TrcWpiLogWriter. The files are read back with a small wpilog reader written
 * here from the WPILib data log format specification (allwpilib wpiutil/doc/datalog.adoc), independent of the
 * writer's code: it accepts every record header field length the format allows, not only the ones the writer uses.
 */
public class TrcWpiLogWriterTest
{
    private static final String LOG_NAME = "Test";

    @TempDir
    Path tempDir;

    /**
     * This class holds an entry read from a wpilog file.
     */
    private static class Entry
    {
        final String name;
        final String type;
        final String metadata;
        final List<Long> timestamps = new ArrayList<>();
        final List<Double> values = new ArrayList<>();

        Entry(String name, String type, String metadata)
        {
            this.name = name;
            this.type = type;
            this.metadata = metadata;
        }   //Entry
    }   //class Entry

    /**
     * This class holds a wpilog file read back.
     */
    private static class WpiLog
    {
        int version;
        String extraHeader;
        final Map<String, Entry> entries = new HashMap<>();
    }   //class WpiLog

    /**
     * This method reads an unsigned little-endian integer of the given length.
     *
     * @param buf specifies the buffer.
     * @param length specifies the length in bytes (1 to 8).
     * @return the value.
     */
    private static long readUInt(ByteBuffer buf, int length)
    {
        long value = 0;

        for (int i = 0; i < length; i++)
        {
            value |= (buf.get() & 0xffL) << (8*i);
        }

        return value;
    }   //readUInt

    /**
     * This method reads a length-prefixed (uint32) UTF-8 string.
     *
     * @param buf specifies the buffer.
     * @return the string.
     */
    private static String readString(ByteBuffer buf)
    {
        byte[] bytes = new byte[(int) readUInt(buf, 4)];

        buf.get(bytes);
        return new String(bytes, StandardCharsets.UTF_8);
    }   //readString

    /**
     * This method reads a wpilog file: header, start control records and "double" data records.
     *
     * @param file specifies the file.
     * @return the log read back.
     * @throws IOException if the file can't be read.
     */
    private static WpiLog readLog(File file) throws IOException
    {
        ByteBuffer buf = ByteBuffer.wrap(Files.readAllBytes(file.toPath())).order(ByteOrder.LITTLE_ENDIAN);
        WpiLog log = new WpiLog();
        Map<Long, Entry> byId = new HashMap<>();
        byte[] magic = new byte[6];

        buf.get(magic);
        assertEquals("WPILOG", new String(magic, StandardCharsets.US_ASCII), "magic");
        log.version = (int) readUInt(buf, 2);
        log.extraHeader = readString(buf);

        while (buf.hasRemaining())
        {
            int header = buf.get() & 0xff;
            long entryId = readUInt(buf, (header & 0x3) + 1);
            int payloadSize = (int) readUInt(buf, ((header >> 2) & 0x3) + 1);
            long timestamp = readUInt(buf, ((header >> 4) & 0x7) + 1);
            ByteBuffer payload = buf.slice().order(ByteOrder.LITTLE_ENDIAN);

            payload.limit(payloadSize);
            buf.position(buf.position() + payloadSize);
            if (entryId == 0)
            {
                // Control record: 0 = start, 1 = finish, 2 = set metadata.
                if (payload.get() == 0)
                {
                    long id = readUInt(payload, 4);
                    Entry entry = new Entry(readString(payload), readString(payload), readString(payload));
                    byId.put(id, entry);
                    log.entries.put(entry.name, entry);
                }
            }
            else
            {
                Entry entry = byId.get(entryId);
                assertEquals("double", entry.type, "data record type");
                assertEquals(8, payloadSize, "double payload size");
                entry.timestamps.add(timestamp);
                entry.values.add(payload.getDouble());
            }
        }

        return log;
    }   //readLog

    /**
     * Verifies the file header and the entries: one per column plus the mode time, with names, type and units.
     */
    @Test
    public void testHeaderAndEntries() throws IOException
    {
        File file = tempDir.resolve("entries.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath(), LOG_NAME);

        writer.begin(new String[] {"rpm", "angle", "count"}, new String[] {"rpm", "deg", null});
        writer.close();

        WpiLog log = readLog(file);
        assertEquals(0x0100, log.version, "version 1.0");
        assertTrue(log.extraHeader.startsWith("TRC " + LOG_NAME), "extra header");
        assertEquals(4, log.entries.size());
        assertEquals("{\"unit\":\"rpm\"}", log.entries.get(LOG_NAME + "/rpm").metadata);
        assertEquals("{\"unit\":\"deg\"}", log.entries.get(LOG_NAME + "/angle").metadata);
        assertEquals("", log.entries.get(LOG_NAME + "/count").metadata);
        assertEquals("{\"unit\":\"s\"}", log.entries.get(LOG_NAME + "/modeTime").metadata);
        for (Entry entry: log.entries.values())
        {
            assertEquals("double", entry.type);
            assertTrue(entry.values.isEmpty());
        }
    }   //testHeaderAndEntries

    /**
     * Verifies the values and timestamps of appended samples: the timestamps are in microseconds and keep the sample
     * spacing, and the mode time entry follows the sample times.
     */
    @Test
    public void testValuesAndTimestamps() throws IOException
    {
        File file = tempDir.resolve("values.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath(), LOG_NAME);
        double[] values = new double[2];
        int numSamples = 500;

        writer.begin(new String[] {"a", "b"}, null);
        double t0 = TrcTimer.getCurrentTime();
        for (int i = 0; i < numSamples; i++)
        {
            values[0] = i*1.5;
            values[1] = -i*0.25;
            writer.append(t0 + i*0.02, values);
        }
        writer.close();

        WpiLog log = readLog(file);
        Entry a = log.entries.get(LOG_NAME + "/a");
        Entry b = log.entries.get(LOG_NAME + "/b");
        Entry modeTime = log.entries.get(LOG_NAME + "/modeTime");
        assertEquals(numSamples, a.values.size());
        assertEquals(numSamples, b.values.size());
        assertEquals(numSamples, modeTime.values.size());
        for (int i = 0; i < numSamples; i++)
        {
            assertEquals(i*1.5, a.values.get(i), 0.0, "a[" + i + "]");
            assertEquals(-i*0.25, b.values.get(i), 0.0, "b[" + i + "]");
            assertEquals(i*20000L, a.timestamps.get(i) - a.timestamps.get(0), 1.0, "timestamp[" + i + "]");
            assertEquals(a.timestamps.get(i), b.timestamps.get(i), "same timestamp for all columns");
            assertEquals(i*0.02, modeTime.values.get(i) - modeTime.values.get(0), 1.0e-6, "modeTime[" + i + "]");
        }
    }   //testValuesAndTimestamps

    /**
     * Verifies that a long recording grows the buffer without losing samples (flush period longer than the run).
     */
    @Test
    public void testBufferGrowth() throws IOException
    {
        File file = tempDir.resolve("growth.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath(), LOG_NAME, 10.0);
        double[] values = new double[8];
        int numSamples = 5000;
        double t0 = TrcTimer.getCurrentTime();

        writer.begin(new String[] {"c0", "c1", "c2", "c3", "c4", "c5", "c6", "c7"}, null);
        for (int i = 0; i < numSamples; i++)
        {
            for (int j = 0; j < values.length; j++)
            {
                values[j] = i*10 + j;
            }
            writer.append(t0 + i*0.001, values);
        }
        writer.close();

        WpiLog log = readLog(file);
        for (int j = 0; j < values.length; j++)
        {
            Entry entry = log.entries.get(LOG_NAME + "/c" + j);
            assertEquals(numSamples, entry.values.size(), "c" + j);
            assertEquals((numSamples - 1)*10.0 + j, entry.values.get(numSamples - 1), 0.0, "last c" + j);
        }
    }   //testBufferGrowth

    /**
     * Verifies that the writer thread writes the data within the flush period, without close (crash safety).
     */
    @Test
    public void testFlushWithoutClose() throws Exception
    {
        File file = tempDir.resolve("flush.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath(), LOG_NAME, 0.05);
        double t0 = TrcTimer.getCurrentTime();

        writer.begin(new String[] {"x"}, null);
        for (int i = 0; i < 100; i++)
        {
            writer.append(t0 + i*0.01, new double[] {i});
        }
        Thread.sleep(300);

        WpiLog log = readLog(file);
        assertEquals(100, log.entries.get(LOG_NAME + "/x").values.size(), "samples on disk before close");
        writer.close();
    }   //testFlushWithoutClose

    /**
     * Verifies that appending after close and closing twice have no effect, and that begin can't be called twice.
     */
    @Test
    public void testCloseAndBeginRules() throws IOException
    {
        File file = tempDir.resolve("rules.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath(), LOG_NAME);

        writer.begin(new String[] {"x"}, null);
        assertThrows(IllegalStateException.class, () -> writer.begin(new String[] {"x"}, null));
        writer.append(TrcTimer.getCurrentTime(), new double[] {1.0});
        writer.close();
        long size = file.length();
        writer.append(TrcTimer.getCurrentTime(), new double[] {2.0});
        writer.close();

        assertEquals(size, file.length(), "nothing written after close");
        assertArrayEquals(
            new Object[] {1.0}, readLog(file).entries.get(LOG_NAME + "/x").values.toArray(), "only the first sample");
    }   //testCloseAndBeginRules

    /**
     * Verifies that a file that can't be created doesn't throw: the writer drops the data.
     */
    @Test
    public void testUnwritablePath()
    {
        File file = tempDir.resolve("no_such_folder").resolve("x.wpilog").toFile();
        TrcWpiLogWriter writer = new TrcWpiLogWriter("test", file.getPath(), LOG_NAME);

        writer.begin(new String[] {"x"}, null);
        writer.append(TrcTimer.getCurrentTime(), new double[] {1.0});
        writer.close();
        assertFalse(file.exists());
    }   //testUnwritablePath

    /**
     * Verifies that the flush period must be greater than zero.
     */
    @Test
    public void testInvalidFlushPeriod()
    {
        assertThrows(IllegalArgumentException.class, () -> new TrcWpiLogWriter("test", "x.wpilog", LOG_NAME, 0.0));
    }   //testInvalidFlushPeriod

}   //class TrcWpiLogWriterTest
