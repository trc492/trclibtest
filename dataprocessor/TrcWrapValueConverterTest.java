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

package trclib.dataprocessor;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.lang.reflect.Method;

import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements JUnit tests for TrcWrapValueConverter: counting crossovers, the glitch guard, the continuous
 * value between converter task runs, and syncContinuousValue. The sensor is a settable value in the range 0 to 1 (one
 * encoder revolution). The converter task normally runs on its own thread; here it is called directly, once per
 * sample, so each test controls exactly what the task sees. Time is simulated too (TrcTimer's platform time source):
 * each sample advances it by SAMPLE_INTERVAL unless a test adds a delay.
 */
public class TrcWrapValueConverterTest
{
    private static final double TOLERANCE = 1.0e-9;
    private static final double SAMPLE_INTERVAL = 0.05;
    // With SAMPLE_INTERVAL, the value can move at most 0.25 revolution per sample.
    private static final double MAX_SPEED = 5.0;

    // Simulated sensor reading, set by the tests.
    private double reading = 0.0;
    // Simulated time in nanoseconds.
    private long nanoTime = 0;

    /**
     * This method makes TrcTimer use the simulated time.
     */
    @BeforeEach
    public void useSimulatedTime()
    {
        nanoTime = 0;
        TrcTimer.setPlatformTimeSource(() -> nanoTime);
    }   //useSimulatedTime

    /**
     * This method makes TrcTimer use the system time again.
     */
    @AfterEach
    public void useSystemTime()
    {
        TrcTimer.setPlatformTimeSource(System::nanoTime);
    }   //useSystemTime

    /**
     * This method advances the simulated time.
     *
     * @param seconds specifies the time to advance in seconds.
     */
    private void advanceTime(double seconds)
    {
        nanoTime += (long) (seconds*1.0e9);
    }   //advanceTime

    /**
     * This method creates a converter on the simulated sensor (range 0 to 1), starting at the given reading.
     *
     * @param startReading specifies the initial sensor reading.
     * @return created converter.
     */
    private TrcWrapValueConverter createConverter(double startReading)
    {
        reading = startReading;
        TrcWrapValueConverter converter = new TrcWrapValueConverter("TestConverter", () -> reading, 0.0, 1.0);
        converter.resetConverter();
        return converter;
    }   //createConverter

    /**
     * This method feeds the sensor readings to the converter, running its task once per reading, SAMPLE_INTERVAL
     * apart.
     *
     * @param converter specifies the converter.
     * @param readings specifies the sensor readings, in order.
     * @throws Exception if the converter task can't be called.
     */
    private void feed(TrcWrapValueConverter converter, double... readings) throws Exception
    {
        // converterTask is private: it is called through reflection with the arguments TrcTaskMgr would pass.
        Method task = TrcWrapValueConverter.class.getDeclaredMethod(
            "converterTask", TrcTaskMgr.TaskType.class, TrcRobot.RunMode.class, boolean.class);
        task.setAccessible(true);
        for (double r: readings)
        {
            advanceTime(SAMPLE_INTERVAL);
            reading = r;
            task.invoke(converter, TrcTaskMgr.TaskType.STANDALONE_TASK, null, false);
        }
    }   //feed

    /**
     * This method checks that crossovers are counted in both directions without the glitch guard.
     *
     * @throws Exception if the converter task can't be called.
     */
    @Test
    public void countsCrossovers() throws Exception
    {
        TrcWrapValueConverter converter = createConverter(0.5);

        feed(converter, 0.7, 0.9, 0.1, 0.4, 0.7, 0.9, 0.1);
        assertEquals(2, converter.getRotations());
        assertEquals(2.1, converter.getContinuousValue(), TOLERANCE);
        feed(converter, 0.9, 0.5, 0.1, 0.9);
        assertEquals(0, converter.getRotations());
        assertEquals(0.9, converter.getContinuousValue(), TOLERANCE);
    }   //countsCrossovers

    /**
     * This method checks that without the glitch guard a reading that decays to 0 and jumps back miscounts (the case
     * the guard is for), and that a glitch that jumps to 0 and straight back does not.
     *
     * @throws Exception if the converter task can't be called.
     */
    @Test
    public void glitchWithoutGuard() throws Exception
    {
        TrcWrapValueConverter converter = createConverter(0.6);

        feed(converter, 0.0, 0.6);
        assertEquals(0, converter.getRotations());
        feed(converter, 0.3, 0.0, 0.6);
        assertEquals(-1, converter.getRotations());
    }   //glitchWithoutGuard

    /**
     * This method checks that with the glitch guard on, glitches don't change the count and real crossovers still
     * count.
     *
     * @throws Exception if the converter task can't be called.
     */
    @Test
    public void glitchGuard() throws Exception
    {
        TrcWrapValueConverter converter = createConverter(0.6);

        converter.setMaxSpeed(MAX_SPEED);
        // Decaying glitch, then a glitch straight to 0 and back.
        feed(converter, 0.3, 0.0, 0.6, 0.0, 0.6);
        assertEquals(0, converter.getRotations());
        // Real crossovers, forward then backward.
        feed(converter, 0.8, 0.95, 0.05, 0.2);
        assertEquals(1, converter.getRotations());
        assertEquals(1.2, converter.getContinuousValue(), TOLERANCE);
        feed(converter, 0.05, 0.9);
        assertEquals(0, converter.getRotations());
        // A glitch from near the wrap point looks like a crossover, but its recovery counts back.
        feed(converter, 0.85, 0.0, 0.85);
        assertEquals(0, converter.getRotations());
    }   //glitchGuard

    /**
     * This method checks that the continuous value counts a crossover that the converter task hasn't seen yet.
     *
     * @throws Exception if the converter task can't be called.
     */
    @Test
    public void continuousValueBetweenTaskRuns() throws Exception
    {
        TrcWrapValueConverter converter = createConverter(0.5);

        feed(converter, 0.95);
        // The sensor crossed the wrap point after the task's last sample.
        reading = 0.05;
        assertEquals(1.05, converter.getContinuousValue(), TOLERANCE);
        assertEquals(0, converter.getRotations());
        feed(converter, 0.05);
        assertEquals(1, converter.getRotations());
        assertEquals(1.05, converter.getContinuousValue(), TOLERANCE);
    }   //continuousValueBetweenTaskRuns

    /**
     * This method checks that syncContinuousValue sets the count from a known value, and that later crossovers count
     * from there.
     *
     * @throws Exception if the converter task can't be called.
     */
    @Test
    public void syncContinuousValue() throws Exception
    {
        TrcWrapValueConverter converter = createConverter(0.3);

        converter.syncContinuousValue(2.25);
        assertEquals(2, converter.getRotations());
        assertEquals(2.3, converter.getContinuousValue(), TOLERANCE);
        converter.syncContinuousValue(-0.8);
        assertEquals(-1, converter.getRotations());
        assertEquals(-0.7, converter.getContinuousValue(), TOLERANCE);
        feed(converter, 0.1, 0.9);
        assertEquals(-2, converter.getRotations());
    }   //syncContinuousValue

    /**
     * This method checks that the glitch guard allows for a delayed sample (e.g. a garbage collector pause): a
     * crossover too far for one sample interval counts after a longer delay, and a jump that could be a crossover in
     * a delay that long counts as without the guard.
     *
     * @throws Exception if the converter task can't be called.
     */
    @Test
    public void glitchGuardDelayedSample() throws Exception
    {
        TrcWrapValueConverter converter = createConverter(0.6);

        converter.setMaxSpeed(MAX_SPEED);
        // 0.35 across the wrap point is too far for one sample interval (0.25).
        feed(converter, 0.75, 0.1);
        assertEquals(0, converter.getRotations());
        // After a delay, the same move is possible (0.08 s: 0.4).
        feed(converter, 0.75);
        advanceTime(0.08 - SAMPLE_INTERVAL);
        feed(converter, 0.1);
        assertEquals(1, converter.getRotations());
        // After a delay long enough to move half a revolution, a jump counts as a crossover.
        feed(converter, 0.6);
        advanceTime(0.2);
        feed(converter, 0.0);
        assertEquals(2, converter.getRotations());
    }   //glitchGuardDelayedSample

    /**
     * This method checks that setMaxSpeed rejects a speed that is not positive.
     */
    @Test
    public void maxSpeedRange()
    {
        TrcWrapValueConverter converter = createConverter(0.0);

        assertThrows(IllegalArgumentException.class, () -> converter.setMaxSpeed(0.0));
        assertThrows(IllegalArgumentException.class, () -> converter.setMaxSpeed(-1.0));
        converter.setMaxSpeed(MAX_SPEED);
        converter.setMaxSpeed(null);
    }   //maxSpeedRange

}   //class TrcWrapValueConverterTest
