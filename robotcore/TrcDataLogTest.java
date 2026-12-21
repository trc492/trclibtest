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
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.File;
import java.io.IOException;
import java.nio.file.Path;

import trclib.pathdrive.TrcPose2D;
import trclib.pathdrive.TrcPose3D;
import trclib.timer.TrcTimer;

/**
 * This class implements JUnit tests for TrcDataLog: last values without a file, writing every entry type into the
 * mode's file, pose struct conversion and schemas, timestamps on the platform time base, entries started again in a
 * new file, and the rename at close. The files are read back with WpiLogTestReader. The expected pose quaternion is
 * computed independently from a rotation matrix (yaw, then pitch, then roll), not with the entry's formula.
 */
public class TrcDataLogTest
{
    private static final double METERS_PER_INCH = 0.0254;

    @TempDir
    Path tempDir;

    /**
     * This method closes a data log left open by a test, so the next test starts with none.
     */
    @AfterEach
    public void closeDataLog()
    {
        TrcDataLog.close(null);
    }   //closeDataLog

    /**
     * This method returns the only file in the temporary folder.
     *
     * @return the data log file.
     */
    private File getOnlyFile()
    {
        File[] files = tempDir.toFile().listFiles();

        assertNotNull(files);
        assertEquals(1, files.length, "one data log file");
        return files[0];
    }   //getOnlyFile

    /**
     * Verifies that entries keep their last values while no data log file is open (the Dashboard displays them), and
     * that array and pose last values are copies.
     */
    @Test
    public void testLastValuesWithoutFile()
    {
        TrcDataLog.DoubleEntry d = new TrcDataLog.DoubleEntry("T/d", "A");
        TrcDataLog.BooleanEntry b = new TrcDataLog.BooleanEntry("T/b");
        TrcDataLog.StringEntry s = new TrcDataLog.StringEntry("T/s");
        TrcDataLog.DoubleArrayEntry a = new TrcDataLog.DoubleArrayEntry("T/a", null);
        TrcDataLog.Pose2dEntry p = new TrcDataLog.Pose2dEntry("T/p");
        double[] values = {1.0, 2.0};
        TrcPose2D pose = new TrcPose2D(10.0, 20.0, 30.0);

        assertFalse(TrcDataLog.isOpen());
        assertFalse(d.hasLastValue());
        assertTrue(Double.isNaN(d.getLastValue()));
        assertFalse(b.hasLastValue());
        assertNull(s.getLastValue());
        assertNull(a.getLastValue());
        assertNull(p.getLastValue());

        d.append(1.5);
        b.append(true);
        s.append("Idle");
        a.append(values);
        p.append(pose);
        // The caller may reuse its array and pose: the entries keep copies.
        values[0] = 99.0;
        pose.x = 99.0;

        assertEquals(1.5, d.getLastValue(), 0.0);
        assertTrue(b.getLastValue());
        assertEquals("Idle", s.getLastValue());
        assertArrayEquals(new double[] {1.0, 2.0}, a.getLastValue(), 0.0);
        assertEquals(10.0, p.getLastValue().x, 0.0);
        assertEquals(30.0, p.getLastValue().angle, 0.0);
        assertTrue(tempDir.toFile().list().length == 0, "nothing written without a file");
    }   //testLastValuesWithoutFile

    /**
     * Verifies that every entry type is written with its type and unit, entries created before the file was opened
     * included, and that the file is renamed at close.
     */
    @Test
    public void testOpenAppendClose() throws IOException
    {
        TrcDataLog.DoubleEntry current = new TrcDataLog.DoubleEntry("Intake/current", "A");
        TrcDataLog.BooleanEntry extended = new TrcDataLog.BooleanEntry("Intake/extended");
        TrcDataLog.StringEntry state = new TrcDataLog.StringEntry("Intake/state");
        TrcDataLog.DoubleArrayEntry powers = new TrcDataLog.DoubleArrayEntry("DriveBase/drivePower", null);

        assertTrue(TrcDataLog.open(tempDir.toString(), "Test"));
        assertTrue(TrcDataLog.isOpen());
        assertTrue(TrcDataLog.getFilePath().endsWith("!Test.wpilog"));
        current.append(2.5);
        current.append(3.0);
        extended.append(true);
        state.append("Intake");
        powers.append(new double[] {0.5, -0.5, 0.25, -0.25});
        TrcDataLog.close("Final");
        assertFalse(TrcDataLog.isOpen());

        File file = getOnlyFile();
        assertTrue(file.getName().matches("\\d{8}@\\d{6}!Final\\.wpilog"), "renamed: " + file.getName());
        WpiLogTestReader log = new WpiLogTestReader(file);
        assertTrue(log.extraHeader.startsWith("TRC data log"));
        assertEquals("double", log.entries.get("Intake/current").type);
        assertEquals("{\"unit\":\"A\"}", log.entries.get("Intake/current").metadata);
        assertEquals(2, log.entries.get("Intake/current").payloads.size());
        assertEquals(3.0, log.entries.get("Intake/current").getDouble(1), 0.0);
        assertEquals("boolean", log.entries.get("Intake/extended").type);
        assertArrayEquals(new byte[] {1}, log.entries.get("Intake/extended").payloads.get(0));
        assertEquals("Intake", log.entries.get("Intake/state").getString(0));
        assertEquals("double[]", log.entries.get("DriveBase/drivePower").type);
        assertArrayEquals(
            new double[] {0.5, -0.5, 0.25, -0.25}, log.entries.get("DriveBase/drivePower").getDoubles(0), 0.0);
    }   //testOpenAppendClose

    /**
     * Verifies the Pose2d and Pose3d struct entries: their schemas (nested ones first, each once) and the conversion
     * to meters, radians and quaternion.
     */
    @Test
    public void testPoseStructs() throws IOException
    {
        TrcDataLog.Pose2dEntry pose2d = new TrcDataLog.Pose2dEntry("DriveBase/pose");
        TrcDataLog.Pose2dEntry target2d = new TrcDataLog.Pose2dEntry("Vision/target");
        TrcDataLog.Pose3dEntry pose3d = new TrcDataLog.Pose3dEntry("Vision/camera");
        double roll = 10.0, pitch = -20.0, yaw = 30.0;

        TrcDataLog.open(tempDir.toString(), null);
        pose2d.append(new TrcPose2D(10.0, -20.0, 90.0));
        target2d.append(new TrcPose2D(1.0, 2.0, 3.0));
        pose3d.append(new TrcPose3D(1.0, 2.0, 3.0, roll, pitch, yaw));
        TrcDataLog.close(null);

        WpiLogTestReader log = new WpiLogTestReader(getOnlyFile());
        assertEquals("struct:Pose2d", log.entries.get("DriveBase/pose").type);
        assertArrayEquals(
            new double[] {10.0*METERS_PER_INCH, -20.0*METERS_PER_INCH, Math.PI/2.0},
            log.entries.get("DriveBase/pose").getDoubles(0), 1.0e-12);
        assertSchema(log, "Translation2d", "double x;double y");
        assertSchema(log, "Rotation2d", "double value");
        assertSchema(log, "Pose2d", "Translation2d translation;Rotation2d rotation");
        assertSchema(log, "Translation3d", "double x;double y;double z");
        assertSchema(log, "Quaternion", "double w;double x;double y;double z");
        assertSchema(log, "Rotation3d", "Quaternion q");
        assertSchema(log, "Pose3d", "Translation3d translation;Rotation3d rotation");
        // A schema goes before the entries that use it, and nested schemas before the schema using them.
        assertTrue(schemaIndex(log, "Translation2d") < schemaIndex(log, "Pose2d"));
        assertTrue(schemaIndex(log, "Pose2d") < log.entries.get("DriveBase/pose").startRecordIndex);
        assertTrue(schemaIndex(log, "Quaternion") < schemaIndex(log, "Rotation3d"));
        assertTrue(schemaIndex(log, "Pose3d") < log.entries.get("Vision/camera").startRecordIndex);

        double[] p3 = log.entries.get("Vision/camera").getDoubles(0);
        assertEquals(7, p3.length);
        assertArrayEquals(
            new double[] {1.0*METERS_PER_INCH, 2.0*METERS_PER_INCH, 3.0*METERS_PER_INCH},
            new double[] {p3[0], p3[1], p3[2]}, 1.0e-12);
        double[] q = quaternionFromMatrix(Math.toRadians(roll), Math.toRadians(pitch), Math.toRadians(yaw));
        // q and -q are the same rotation: compare with the sign of w matched.
        double sign = Math.signum(q[0]*p3[3]);
        assertArrayEquals(q, new double[] {sign*p3[3], sign*p3[4], sign*p3[5], sign*p3[6]}, 1.0e-12);
    }   //testPoseStructs

    /**
     * This method checks that a struct schema is in the log once, with the given text.
     *
     * @param log specifies the log read back.
     * @param typeName specifies the struct type name.
     * @param schema specifies the expected schema text.
     */
    private static void assertSchema(WpiLogTestReader log, String typeName, String schema)
    {
        WpiLogTestReader.Entry entry = log.entries.get("/.schema/struct:" + typeName);

        assertNotNull(entry, typeName + " schema");
        assertEquals("structschema", entry.type);
        assertEquals(1, entry.payloads.size(), typeName + " schema once");
        assertEquals(schema, entry.getString(0));
    }   //assertSchema

    /**
     * This method returns the position of a struct schema's start record among all the records.
     *
     * @param log specifies the log read back.
     * @param typeName specifies the struct type name.
     * @return the start record position.
     */
    private static int schemaIndex(WpiLogTestReader log, String typeName)
    {
        return log.entries.get("/.schema/struct:" + typeName).startRecordIndex;
    }   //schemaIndex

    /**
     * This method computes the quaternion (w, x, y, z) of the rotation yaw about Z, then pitch about the new Y, then
     * roll about the new X, from its rotation matrix Rz(yaw)*Ry(pitch)*Rx(roll).
     *
     * @param roll specifies the roll in radians.
     * @param pitch specifies the pitch in radians.
     * @param yaw specifies the yaw in radians.
     * @return the quaternion.
     */
    private static double[] quaternionFromMatrix(double roll, double pitch, double yaw)
    {
        double[][] rx = {{1, 0, 0}, {0, Math.cos(roll), -Math.sin(roll)}, {0, Math.sin(roll), Math.cos(roll)}};
        double[][] ry = {{Math.cos(pitch), 0, Math.sin(pitch)}, {0, 1, 0}, {-Math.sin(pitch), 0, Math.cos(pitch)}};
        double[][] rz = {{Math.cos(yaw), -Math.sin(yaw), 0}, {Math.sin(yaw), Math.cos(yaw), 0}, {0, 0, 1}};
        double[][] m = multiply(rz, multiply(ry, rx));
        // Standard matrix to quaternion conversion, valid when w is not near 0 (the test angles keep it so).
        double w = Math.sqrt(1.0 + m[0][0] + m[1][1] + m[2][2])/2.0;

        return new double[] {
            w, (m[2][1] - m[1][2])/(4.0*w), (m[0][2] - m[2][0])/(4.0*w), (m[1][0] - m[0][1])/(4.0*w)};
    }   //quaternionFromMatrix

    /**
     * This method multiplies two 3x3 matrices.
     *
     * @param a specifies the left matrix.
     * @param b specifies the right matrix.
     * @return the product.
     */
    private static double[][] multiply(double[][] a, double[][] b)
    {
        double[][] c = new double[3][3];

        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                for (int k = 0; k < 3; k++)
                {
                    c[i][j] += a[i][k]*b[k][j];
                }
            }
        }

        return c;
    }   //multiply

    /**
     * Verifies the record timestamps: the given time in microseconds, or the current platform time when none is given.
     */
    @Test
    public void testTimestamps() throws IOException
    {
        TrcDataLog.DoubleEntry entry = new TrcDataLog.DoubleEntry("T/x", null);

        TrcDataLog.open(tempDir.toString(), null);
        long before = TrcTimer.getNanoTime()/1000;
        entry.append(1.0);
        long after = TrcTimer.getNanoTime()/1000;
        entry.append(2.0, 12.345678);
        TrcDataLog.close(null);

        WpiLogTestReader.Entry e = new WpiLogTestReader(getOnlyFile()).entries.get("T/x");
        assertTrue(e.timestamps.get(0) >= before && e.timestamps.get(0) <= after, "current platform time");
        assertEquals(12345678L, e.timestamps.get(1), "given time in microseconds");
    }   //testTimestamps

    /**
     * Verifies that an entry is started again in the next mode's file, and that a second open while one is open
     * fails.
     */
    @Test
    public void testNextFile() throws IOException
    {
        TrcDataLog.DoubleEntry entry = new TrcDataLog.DoubleEntry("T/x", null);
        File first = tempDir.resolve("first").toFile();
        File second = tempDir.resolve("second").toFile();

        assertTrue(TrcDataLog.open(first.getPath(), "Auto"));
        assertFalse(TrcDataLog.open(second.getPath(), "TeleOp"), "already open");
        entry.append(1.0);
        TrcDataLog.close(null);
        assertTrue(TrcDataLog.open(second.getPath(), "TeleOp"));
        entry.append(2.0);
        TrcDataLog.close(null);

        File[] firstFiles = first.listFiles();
        File[] secondFiles = second.listFiles();
        assertNotNull(firstFiles);
        assertNotNull(secondFiles);
        assertTrue(firstFiles[0].getName().endsWith("!Auto.wpilog"), "not renamed with a null name");
        assertEquals(1.0, new WpiLogTestReader(firstFiles[0]).entries.get("T/x").getDouble(0), 0.0);
        assertEquals(2.0, new WpiLogTestReader(secondFiles[0]).entries.get("T/x").getDouble(0), 0.0);
    }   //testNextFile

    /**
     * Verifies that the file renamed at close carries the mode start time when it was marked.
     */
    @Test
    public void testRenameWithModeStart() throws Exception
    {
        TrcDataLog.open(tempDir.toString(), "Init");
        // The file name's time has a resolution of one second: mark the mode start in a later second.
        Thread.sleep(1100);
        String before = TrcTimer.getEpochTimeString();
        TrcDataLog.markModeStart();
        String after = TrcTimer.getEpochTimeString();
        TrcDataLog.close("Q12_Auto");

        String name = getOnlyFile().getName();
        assertTrue(
            name.equals(before + "!Q12_Auto.wpilog") || name.equals(after + "!Q12_Auto.wpilog"),
            "mode start time in the name: " + name);
    }   //testRenameWithModeStart

}   //class TrcDataLogTest
