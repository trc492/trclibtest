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

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.io.File;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * This class reads a wpilog file back for the data log tests. It is written from the WPILib data log format
 * specification (allwpilib wpiutil/doc/datalog.adoc), independent of the writer's code: it accepts every record header
 * field length the format allows, not only the ones the writer uses, and keeps each data record's raw payload so the
 * tests decode it by its type.
 */
class WpiLogTestReader
{
    /**
     * This class holds an entry read from a wpilog file.
     */
    static class Entry
    {
        final long id;
        final String name;
        final String type;
        final String metadata;
        // Position of the entry's start record among all the records of the file.
        final int startRecordIndex;
        final List<Long> timestamps = new ArrayList<>();
        final List<byte[]> payloads = new ArrayList<>();

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param id specifies the entry ID.
         * @param name specifies the entry name.
         * @param type specifies the entry type.
         * @param metadata specifies the entry metadata.
         * @param startRecordIndex specifies the position of the start record among all the records.
         */
        Entry(long id, String name, String type, String metadata, int startRecordIndex)
        {
            this.id = id;
            this.name = name;
            this.type = type;
            this.metadata = metadata;
            this.startRecordIndex = startRecordIndex;
        }   //Entry

        /**
         * This method returns a data record's payload as little-endian doubles (a "double", "double[]" or all-double
         * struct record).
         *
         * @param index specifies the data record index.
         * @return the doubles.
         */
        double[] getDoubles(int index)
        {
            ByteBuffer buf = ByteBuffer.wrap(payloads.get(index)).order(ByteOrder.LITTLE_ENDIAN);
            double[] values = new double[payloads.get(index).length/8];

            for (int i = 0; i < values.length; i++)
            {
                values[i] = buf.getDouble();
            }

            return values;
        }   //getDoubles

        /**
         * This method returns a "double" data record's value.
         *
         * @param index specifies the data record index.
         * @return the value.
         */
        double getDouble(int index)
        {
            assertEquals(8, payloads.get(index).length, name + ": double payload size");
            return getDoubles(index)[0];
        }   //getDouble

        /**
         * This method returns a data record's payload as a UTF-8 string ("string" and "structschema" records).
         *
         * @param index specifies the data record index.
         * @return the string.
         */
        String getString(int index)
        {
            return new String(payloads.get(index), StandardCharsets.UTF_8);
        }   //getString

    }   //class Entry

    int version;
    String extraHeader;
    final Map<String, Entry> entries = new HashMap<>();

    /**
     * Constructor: Creates an instance of the object by reading the file: the header, the start control records and
     * all data records.
     *
     * @param file specifies the file.
     * @throws IOException if the file can't be read.
     */
    WpiLogTestReader(File file) throws IOException
    {
        ByteBuffer buf = ByteBuffer.wrap(Files.readAllBytes(file.toPath())).order(ByteOrder.LITTLE_ENDIAN);
        Map<Long, Entry> byId = new HashMap<>();
        byte[] magic = new byte[6];
        int recordIndex = 0;

        buf.get(magic);
        assertEquals("WPILOG", new String(magic, StandardCharsets.US_ASCII), "magic");
        version = (int) readUInt(buf, 2);
        extraHeader = readString(buf);

        while (buf.hasRemaining())
        {
            // Record header: field lengths byte, then entry ID, payload size and timestamp of those lengths.
            int header = buf.get() & 0xff;
            long entryId = readUInt(buf, (header & 0x3) + 1);
            int payloadSize = (int) readUInt(buf, ((header >> 2) & 0x3) + 1);
            long timestamp = readUInt(buf, ((header >> 4) & 0x7) + 1);
            byte[] payload = new byte[payloadSize];

            buf.get(payload);
            if (entryId == 0)
            {
                // Control record: 0 = start, 1 = finish, 2 = set metadata.
                ByteBuffer control = ByteBuffer.wrap(payload).order(ByteOrder.LITTLE_ENDIAN);
                if (control.get() == 0)
                {
                    long id = readUInt(control, 4);
                    Entry entry = new Entry(
                        id, readString(control), readString(control), readString(control), recordIndex);
                    byId.put(id, entry);
                    entries.put(entry.name, entry);
                }
            }
            else
            {
                Entry entry = byId.get(entryId);
                entry.timestamps.add(timestamp);
                entry.payloads.add(payload);
            }
            recordIndex++;
        }
    }   //WpiLogTestReader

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

}   //class WpiLogTestReader
