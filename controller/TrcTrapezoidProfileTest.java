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

package trclib.controller;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * This class implements JUnit tests for TrcTrapezoidProfile: the phase times and set points of symmetric,
 * asymmetric (acceleration different from deceleration) and direction-dependent profiles, trapezoid and triangle, in
 * both directions; and, for every kind of start velocity (toward, away, too fast to stop), that the set points start
 * at the start state, follow the limits of the phase's direction, are continuous and end at rest at the end position.
 */
public class TrcTrapezoidProfileTest
{
    private static final double MAX_VEL = 50.0;
    private static final double MAX_ACCEL = 100.0;
    private static final double MAX_DECEL = 50.0;
    private static final double EPSILON = 1e-9;
    private static final double DT = 0.001;

    /**
     * This method steps through a profile and checks that it starts at the start state, that each phase speeds up at
     * the acceleration limit or slows down at the deceleration limit of the direction of motion, that the velocity
     * stays within the limit of its direction, is continuous and integrates to the position, and that it ends at rest
     * at the end position.
     *
     * @param profile specifies the profile.
     * @param startPos specifies the start position.
     * @param startVel specifies the start velocity (within the limit of its direction).
     * @param endPos specifies the end position.
     * @param posLimits specifies the positive direction limits {maxVel, maxAccel, maxDecel}.
     * @param negLimits specifies the negative direction limits {maxVel, maxAccel, maxDecel}.
     */
    private static void checkProfile(
        TrcTrapezoidProfile profile, double startPos, double startVel, double endPos, double[] posLimits,
        double[] negLimits)
    {
        profile.start(startPos, startVel, endPos);

        assertEquals(startPos, profile.getPosition(0.0), EPSILON);
        assertEquals(startVel, profile.getVelocity(0.0), EPSILON);

        double maxRate = Math.max(Math.max(posLimits[1], posLimits[2]), Math.max(negLimits[1], negLimits[2]));
        double prevPos = profile.getPosition(0.0);
        double prevVel = profile.getVelocity(0.0);
        double integratedPos = prevPos;
        double totalTime = profile.getTotalTime();

        for (double t = DT; t <= totalTime + 10*DT; t += DT)
        {
            double pos = profile.getPosition(t);
            double vel = profile.getVelocity(t);
            // The phase in the middle of the step: its direction of motion and whether it speeds up or slows down.
            double midTime = t - DT/2.0;
            double midVel = profile.getVelocity(midTime);
            double accel = profile.getAcceleration(midTime);

            if (accel != 0.0)
            {
                double[] limits = midVel > 0.0 || midVel == 0.0 && accel > 0.0? posLimits: negLimits;
                boolean speedingUp = accel*midVel > 0.0;
                assertEquals(speedingUp? limits[1]: limits[2], Math.abs(accel), EPSILON, "rate at t=" + midTime);
            }
            assertTrue(Math.abs(vel) <= (vel > 0.0? posLimits[0]: negLimits[0]) + EPSILON, "velocity at t=" + t);
            assertTrue(Math.abs(vel - prevVel) <= maxRate*DT + 1e-6, "velocity jump at t=" + t);
            integratedPos += (prevVel + vel)/2.0*DT;
            prevPos = pos;
            prevVel = vel;
        }

        assertEquals(endPos, prevPos, EPSILON);
        assertEquals(0.0, prevVel, EPSILON);
        assertEquals(endPos, integratedPos, 1e-3);
        assertTrue(profile.isFinished(totalTime));
    }   //checkProfile

    /**
     * This method tests a symmetric trapezoid profile from rest: 0.5 s to reach the maximum velocity over 12.5 units,
     * cruise over 75 units for 1.5 s, then 0.5 s to stop.
     */
    @Test
    public void symmetricTrapezoid()
    {
        TrcTrapezoidProfile profile = new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL);
        profile.start(0.0, 0.0, 100.0);

        assertEquals(2.5, profile.getTotalTime(), EPSILON);
        assertEquals(12.5, profile.getPosition(0.5), EPSILON);
        assertEquals(MAX_VEL, profile.getVelocity(0.5), EPSILON);
        assertEquals(MAX_ACCEL, profile.getAcceleration(0.25), EPSILON);
        assertEquals(50.0, profile.getPosition(1.25), EPSILON);
        assertEquals(0.0, profile.getAcceleration(1.25), EPSILON);
        assertEquals(87.5, profile.getPosition(2.0), EPSILON);
        assertEquals(-MAX_ACCEL, profile.getAcceleration(2.25), EPSILON);
        assertFalse(profile.isFinished(2.4));
        assertTrue(profile.isFinished(2.5));
        assertEquals(100.0, profile.getPosition(3.0), EPSILON);
        assertEquals(0.0, profile.getVelocity(3.0), EPSILON);
    }   //symmetricTrapezoid

    /**
     * This method tests an asymmetric trapezoid profile from rest: 0.5 s to reach the maximum velocity over 12.5
     * units, cruise over 62.5 units for 1.25 s, then 1 s to stop over 25 units.
     */
    @Test
    public void asymmetricTrapezoid()
    {
        TrcTrapezoidProfile profile = new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL, MAX_DECEL);
        profile.start(0.0, 0.0, 100.0);

        assertEquals(2.75, profile.getTotalTime(), EPSILON);
        assertEquals(12.5, profile.getPosition(0.5), EPSILON);
        assertEquals(MAX_ACCEL, profile.getAcceleration(0.25), EPSILON);
        assertEquals(75.0, profile.getPosition(1.75), EPSILON);
        assertEquals(-MAX_DECEL, profile.getAcceleration(2.0), EPSILON);
        assertEquals(MAX_VEL/2.0, profile.getVelocity(2.25), EPSILON);
        assertEquals(100.0, profile.getPosition(2.75), EPSILON);
    }   //asymmetricTrapezoid

    /**
     * This method tests an asymmetric triangle profile in the negative direction: the peak speed covers the distance
     * with both ramps, sqrt(2*a*d*D/(a + d)).
     */
    @Test
    public void asymmetricTriangle()
    {
        TrcTrapezoidProfile profile = new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL, MAX_DECEL);
        profile.start(10.0, 0.0, 0.0);
        double peak = Math.sqrt(2.0*MAX_ACCEL*MAX_DECEL*10.0/(MAX_ACCEL + MAX_DECEL));
        double accelTime = peak/MAX_ACCEL;

        assertEquals(accelTime + peak/MAX_DECEL, profile.getTotalTime(), EPSILON);
        assertEquals(-peak, profile.getVelocity(accelTime), EPSILON);
        assertEquals(10.0 - peak*accelTime/2.0, profile.getPosition(accelTime), EPSILON);
        assertEquals(-MAX_ACCEL, profile.getAcceleration(accelTime/2.0), EPSILON);
        assertEquals(MAX_DECEL, profile.getAcceleration(accelTime + 0.01), EPSILON);
    }   //asymmetricTriangle

    /**
     * This method tests that equal acceleration and deceleration give the same profile as the symmetric constructor.
     */
    @Test
    public void symmetricEqualsEqualRates()
    {
        TrcTrapezoidProfile symmetric = new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL);
        TrcTrapezoidProfile equalRates = new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL, MAX_ACCEL);
        symmetric.start(3.0, -20.0, 70.0);
        equalRates.start(3.0, -20.0, 70.0);

        assertEquals(symmetric.getTotalTime(), equalRates.getTotalTime(), EPSILON);
        for (double t = 0.0; t <= symmetric.getTotalTime(); t += 0.05)
        {
            assertEquals(symmetric.getPosition(t), equalRates.getPosition(t), EPSILON);
            assertEquals(symmetric.getVelocity(t), equalRates.getVelocity(t), EPSILON);
        }
    }   //symmetricEqualsEqualRates

    /**
     * This method tests direction-dependent limits: the negative direction is twice as fast (velocity, acceleration,
     * deceleration), so a 100 unit move down takes 1.5 s and the same move up 2.5 s.
     */
    @Test
    public void directionLimits()
    {
        TrcTrapezoidProfile profile = new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL)
            .setNegativeDirectionLimits(2.0*MAX_VEL, 2.0*MAX_ACCEL, 2.0*MAX_ACCEL);

        profile.start(100.0, 0.0, 0.0);
        assertEquals(1.5, profile.getTotalTime(), EPSILON);
        assertEquals(-2.0*MAX_VEL, profile.getVelocity(0.75), EPSILON);
        profile.start(0.0, 0.0, 100.0);
        assertEquals(2.5, profile.getTotalTime(), EPSILON);
        assertEquals(MAX_VEL, profile.getVelocity(1.25), EPSILON);
    }   //directionLimits

    /**
     * This method tests profiles from rest and start velocities (toward the end, away from it, too fast to stop) with
     * symmetric, asymmetric and direction-dependent limits, plus a zero-length profile.
     */
    @Test
    public void startStates()
    {
        double[] symmetric = {MAX_VEL, MAX_ACCEL, MAX_ACCEL};
        double[] asymmetric = {MAX_VEL, MAX_ACCEL, MAX_DECEL};
        double[] fastNeg = {80.0, 150.0, 300.0};
        double[][] startStates = {
            {0.0, 0.0, 100.0}, {-30.0, 0.0, -200.0}, {0.0, 30.0, 100.0}, {0.0, 30.0, 6.0}, {0.0, -30.0, 100.0},
            {0.0, 40.0, 2.0}, {100.0, -40.0, 98.0}, {100.0, 20.0, 0.0}, {0.0, 50.0, 0.0}, {10.0, 0.0, 0.0}};

        for (double[] s: startStates)
        {
            checkProfile(new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL), s[0], s[1], s[2], symmetric, symmetric);
            checkProfile(
                new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL, MAX_DECEL), s[0], s[1], s[2], asymmetric, asymmetric);
            checkProfile(
                new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL, MAX_DECEL).setNegativeDirectionLimits(
                    fastNeg[0], fastNeg[1], fastNeg[2]),
                s[0], s[1], s[2], asymmetric, fastNeg);
        }

        TrcTrapezoidProfile profile = new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL);
        profile.start(5.0, 0.0, 5.0);
        assertEquals(0.0, profile.getTotalTime(), EPSILON);
        assertEquals(5.0, profile.getPosition(0.0), EPSILON);
        assertTrue(profile.isFinished(0.0));
    }   //startStates

    /**
     * This method tests that a start velocity above the maximum of its direction is clipped and that bad limits are
     * refused.
     */
    @Test
    public void limits()
    {
        TrcTrapezoidProfile profile = new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL).setNegativeDirectionLimits(
            20.0, MAX_ACCEL, MAX_ACCEL);
        profile.start(0.0, 80.0, 100.0);
        assertEquals(MAX_VEL, profile.getVelocity(0.0), EPSILON);
        profile.start(0.0, -80.0, -100.0);
        assertEquals(-20.0, profile.getVelocity(0.0), EPSILON);

        assertThrows(IllegalArgumentException.class, () -> new TrcTrapezoidProfile(0.0, MAX_ACCEL));
        assertThrows(IllegalArgumentException.class, () -> new TrcTrapezoidProfile(MAX_VEL, -1.0));
        assertThrows(IllegalArgumentException.class, () -> new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL, 0.0));
        assertThrows(
            IllegalArgumentException.class,
            () -> new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL).setNegativeDirectionLimits(1.0, 0.0, 1.0));
    }   //limits

}   //class TrcTrapezoidProfileTest
