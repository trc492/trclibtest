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

package trclib.timer;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.concurrent.atomic.AtomicLong;

import trclib.robotcore.TrcEvent;

/**
 * This class implements JUnit tests for TrcTimer: the platform time source, timer expiration, ordering, cancel
 * and re-arm, and sleep. Times
 * are measured with System.nanoTime and the checks allow generous margins so the tests don't depend on the machine's
 * load. A system clock change can't be made from a unit test, so independence from the wall clock is checked by
 * review: expirations and waits use the platform time base, never the epoch time.
 */
public class TrcTimerTest
{
    private static final double TIMEOUT = 2.0;

    /**
     * This method returns the seconds elapsed since the given System.nanoTime value.
     *
     * @param startNanos specifies the start time from System.nanoTime.
     * @return elapsed time in seconds.
     */
    private static double elapsedSince(long startNanos)
    {
        return (System.nanoTime() - startNanos)/1.0e9;
    }   //elapsedSince

    /**
     * This method waits until the event is signaled or the timeout passes.
     *
     * @param event specifies the event to wait for.
     * @param startNanos specifies the start time from System.nanoTime.
     * @return elapsed time in seconds from the start time when the event was signaled, or NaN on timeout.
     */
    private static double waitForSignal(TrcEvent event, long startNanos)
    {
        while (elapsedSince(startNanos) < TIMEOUT)
        {
            if (event.isSignaled())
            {
                return elapsedSince(startNanos);
            }
            Thread.yield();
        }

        return Double.NaN;
    }   //waitForSignal

    @Test
    public void testTimerExpires()
    {
        TrcTimer timer = new TrcTimer("timer");
        TrcEvent event = new TrcEvent("event");
        long startNanos = System.nanoTime();

        timer.set(0.1, event);
        assertTrue(timer.isActive());
        double signalTime = waitForSignal(event, startNanos);
        assertTrue(signalTime >= 0.1, "signaled early at " + signalTime);
        assertTrue(signalTime < 0.5, "signaled late at " + signalTime);
        assertTrue(timer.hasExpired());
        assertFalse(timer.isActive());
        assertFalse(timer.isCanceled());
    }   //testTimerExpires

    @Test
    public void testTimersExpireInOrder()
    {
        double[] times = {0.15, 0.05, 0.10};
        TrcTimer[] timers = new TrcTimer[times.length];
        TrcEvent[] events = new TrcEvent[times.length];
        double[] signalTimes = new double[times.length];
        long startNanos = System.nanoTime();

        for (int i = 0; i < times.length; i++)
        {
            timers[i] = new TrcTimer("timer" + i);
            events[i] = new TrcEvent("event" + i);
            timers[i].set(times[i], events[i]);
        }

        // Poll all the events together so each signal time is taken when that event is signaled.
        Arrays.fill(signalTimes, Double.NaN);
        int signaledCount = 0;
        while (signaledCount < times.length && elapsedSince(startNanos) < TIMEOUT)
        {
            for (int i = 0; i < times.length; i++)
            {
                if (Double.isNaN(signalTimes[i]) && events[i].isSignaled())
                {
                    signalTimes[i] = elapsedSince(startNanos);
                    signaledCount++;
                }
            }
            Thread.yield();
        }

        for (int i = 0; i < times.length; i++)
        {
            assertTrue(signalTimes[i] >= times[i], "timer" + i + " signaled early or not at all: " + signalTimes[i]);
        }
        assertTrue(signalTimes[1] <= signalTimes[2] && signalTimes[2] <= signalTimes[0], "wrong expiration order");
    }   //testTimersExpireInOrder

    @Test
    public void testCancel()
    {
        TrcTimer timer = new TrcTimer("timer");
        TrcEvent event = new TrcEvent("event");

        timer.set(0.1, event);
        timer.cancel();
        assertTrue(timer.isCanceled());
        assertTrue(event.isCanceled());
        TrcTimer.sleep(200);
        assertFalse(event.isSignaled());
        assertFalse(timer.hasExpired());
    }   //testCancel

    @Test
    public void testRearm()
    {
        TrcTimer timer = new TrcTimer("timer");
        TrcEvent event = new TrcEvent("event");
        long startNanos = System.nanoTime();

        timer.set(0.05, event);
        timer.set(0.2, event);
        double signalTime = waitForSignal(event, startNanos);
        assertTrue(signalTime >= 0.2, "re-armed timer signaled at " + signalTime);
        assertFalse(event.isCanceled());
    }   //testRearm

    @Test
    public void testPlatformTimeSource()
    {
        AtomicLong fakeNanos = new AtomicLong(5_000_000_000L);

        try
        {
            TrcTimer.setPlatformTimeSource(fakeNanos::get);
            assertEquals(5_000_000_000L, TrcTimer.getNanoTime());
            assertEquals(5.0, TrcTimer.getCurrentTime(), 1.0e-9);
            assertEquals(5000L, TrcTimer.getCurrentTimeMillis());
            // The mode elapsed time starts over at the new time source.
            assertEquals(0.0, TrcTimer.getModeElapsedTime(), 1.0e-9);
            fakeNanos.set(7_500_000_000L);
            assertEquals(2.5, TrcTimer.getModeElapsedTime(), 1.0e-9);
            TrcTimer.recordModeStartTime();
            fakeNanos.set(8_000_000_000L);
            assertEquals(0.5, TrcTimer.getModeElapsedTime(), 1.0e-9);
            assertEquals(1.0, TrcTimer.getModeElapsedTime(8.5), 1.0e-9);
        }
        finally
        {
            TrcTimer.setPlatformTimeSource(null);
        }
    }   //testPlatformTimeSource

    @Test
    public void testNegativeTimeBase()
    {
        // A platform clock may have any origin: one about 100 s below 0 must still run timers.
        long offsetNanos = System.nanoTime() + 100_000_000_000L;

        try
        {
            TrcTimer.setPlatformTimeSource(() -> System.nanoTime() - offsetNanos);
            assertTrue(TrcTimer.getCurrentTime() < 0.0);
            TrcTimer timer = new TrcTimer("timer");
            TrcEvent event = new TrcEvent("event");
            long startNanos = System.nanoTime();

            timer.set(0.1, event);
            assertTrue(timer.isActive());
            double signalTime = waitForSignal(event, startNanos);
            assertTrue(signalTime >= 0.1 && signalTime < 0.5, "signaled at " + signalTime);
            assertFalse(timer.isActive());
        }
        finally
        {
            TrcTimer.setPlatformTimeSource(null);
        }
    }   //testNegativeTimeBase

    @Test
    public void testSleep()
    {
        long startNanos = System.nanoTime();

        TrcTimer.sleep(100);
        double elapsed = elapsedSince(startNanos);
        assertTrue(elapsed >= 0.1, "slept only " + elapsed);
        assertTrue(elapsed < 0.5, "slept " + elapsed);
    }   //testSleep

}   //class TrcTimerTest
