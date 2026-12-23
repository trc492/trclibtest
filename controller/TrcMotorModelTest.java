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
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import java.util.Random;

/**
 * This class implements JUnit tests for TrcMotorModel.FitAccumulator: the fit recovers known gains from synthetic
 * samples, without gravity, with an elevator's gravity (g = 1) and with an arm's (g = cos), exactly and with noise.
 * The samples cover both directions, slow and accelerating, as the characterization runs do.
 */
public class TrcMotorModelTest
{
    private static final double KS = 0.6;
    private static final double KV = 0.12;
    private static final double KA = 0.03;
    private static final double KG = 1.5;
    // Arm horizontal position in degrees: g = cos(position - ARM_HORIZONTAL).
    private static final double ARM_HORIZONTAL = 90.0;

    /**
     * This enum specifies the gravity of the synthetic mechanism.
     */
    private enum Gravity
    {
        None,
        Elevator,
        Arm
    }   //enum Gravity

    /**
     * This method fills an accumulator with synthetic samples of u = kS*sign(v) + kV*v + kA*a + kG*g (+ noise): both
     * directions, velocities from 2 to 60 units/s, accelerations from -40 to 40 units/s^2, positions over 0 to 180
     * degrees for the arm.
     *
     * @param accum specifies the accumulator.
     * @param gravity specifies the gravity of the mechanism.
     * @param noise specifies the standard deviation of the noise added to u, 0 for none.
     */
    private static void addSamples(TrcMotorModel.FitAccumulator accum, Gravity gravity, double noise)
    {
        Random random = new Random(492);

        for (int i = 0; i < 400; i++)
        {
            double direction = i%2 == 0? 1.0: -1.0;
            double velocity = direction*(2.0 + 58.0*random.nextDouble());
            double acceleration = -40.0 + 80.0*random.nextDouble();
            double position = 180.0*random.nextDouble();
            double g = gravity == Gravity.Elevator? 1.0:
                       gravity == Gravity.Arm? Math.cos(Math.toRadians(position - ARM_HORIZONTAL)): 0.0;
            double u = KS*Math.signum(velocity) + KV*velocity + KA*acceleration + KG*g + noise*random.nextGaussian();

            if (gravity == Gravity.None)
            {
                accum.add(velocity, acceleration, u);
            }
            else
            {
                accum.add(velocity, acceleration, g, u);
            }
        }
    }   //addSamples

    /**
     * This method checks a fit against the known gains.
     *
     * @param fit specifies the fit.
     * @param kG specifies the expected kG.
     * @param tolerance specifies the relative tolerance of each gain.
     */
    private static void checkFit(TrcMotorModel.Fit fit, double kG, double tolerance)
    {
        assertNotNull(fit);
        assertEquals(KS, fit.kS, KS*tolerance);
        assertEquals(KV, fit.kV, KV*tolerance);
        assertEquals(KA, fit.kA, KA*tolerance);
        assertEquals(kG, fit.kG, Math.max(kG, 1.0)*tolerance);
    }   //checkFit

    /**
     * This method checks that exact samples give the exact gains, with and without gravity.
     */
    @Test
    public void exactFit()
    {
        TrcMotorModel.FitAccumulator plain = new TrcMotorModel.FitAccumulator();
        TrcMotorModel.FitAccumulator elevator = new TrcMotorModel.FitAccumulator(true);
        TrcMotorModel.FitAccumulator arm = new TrcMotorModel.FitAccumulator(true);

        addSamples(plain, Gravity.None, 0.0);
        addSamples(elevator, Gravity.Elevator, 0.0);
        addSamples(arm, Gravity.Arm, 0.0);
        checkFit(plain.fit(), 0.0, 1.0e-6);
        checkFit(elevator.fit(), KG, 1.0e-6);
        checkFit(arm.fit(), KG, 1.0e-6);
        assertEquals(1.0, arm.fit().rSquared, 1.0e-9);
    }   //exactFit

    /**
     * This method checks that noisy samples give the gains within a few percent.
     */
    @Test
    public void noisyFit()
    {
        TrcMotorModel.FitAccumulator elevator = new TrcMotorModel.FitAccumulator(true);
        TrcMotorModel.FitAccumulator arm = new TrcMotorModel.FitAccumulator(true);

        addSamples(elevator, Gravity.Elevator, 0.1);
        addSamples(arm, Gravity.Arm, 0.1);
        checkFit(elevator.fit(), KG, 0.05);
        checkFit(arm.fit(), KG, 0.05);
        assertTrue(arm.fit().rSquared > 0.99);
    }   //noisyFit

    /**
     * This method checks that an elevator fit from one direction only is singular (kS and kG both constant), and
     * that too few samples give no fit.
     */
    @Test
    public void singularAndTooFew()
    {
        TrcMotorModel.FitAccumulator oneDirection = new TrcMotorModel.FitAccumulator(true);
        TrcMotorModel.FitAccumulator tooFew = new TrcMotorModel.FitAccumulator();

        for (int i = 0; i < 50; i++)
        {
            double velocity = 5.0 + i;
            oneDirection.add(velocity, i%7, 1.0, KS + KV*velocity + KA*(i%7) + KG);
        }
        assertNull(oneDirection.fit());

        for (int i = 0; i < 5; i++)
        {
            tooFew.add(1.0 + i, i, 1.0 + i);
        }
        assertNull(tooFew.fit());
    }   //singularAndTooFew

    /**
     * This method checks that a sample must match the accumulator's gravity setting.
     */
    @Test
    public void gravityMismatch()
    {
        TrcMotorModel.FitAccumulator plain = new TrcMotorModel.FitAccumulator();
        TrcMotorModel.FitAccumulator withGravity = new TrcMotorModel.FitAccumulator(true);

        assertThrows(IllegalStateException.class, () -> plain.add(1.0, 0.0, 1.0, 1.0));
        assertThrows(IllegalStateException.class, () -> withGravity.add(1.0, 0.0, 1.0));
    }   //gravityMismatch

    /**
     * This method checks a motion profile against the effort budget: along the profile (at the given gravity
     * factor), the model's u = kS*sign(v) + kV*v + kA*a + kG*g stays within the budget in both signs.
     *
     * @param fit specifies the model.
     * @param profile specifies the profile, already started.
     * @param g specifies the gravity factor.
     * @param budget specifies the effort budget.
     */
    private static void checkWithinBudget(TrcMotorModel.Fit fit, TrcTrapezoidProfile profile, double g, double budget)
    {
        for (double t = 0.0005; t < profile.getTotalTime(); t += 0.001)
        {
            double v = profile.getVelocity(t);
            double u = fit.kS*Math.signum(v) + fit.kV*v + fit.kA*profile.getAcceleration(t) + fit.kG*g;
            assertTrue(Math.abs(u) <= budget + 1.0e-6, "u=" + u + " at t=" + t);
        }
    }   //checkWithinBudget

    /**
     * This method tests the motion profile limits: the values for a mechanism without gravity (symmetric directions,
     * deceleration helped by friction), an elevator (faster down than up) and an arm (worst gravity over its range),
     * that profiles with them stay within the effort budget, and null when the budget can't move the mechanism.
     */
    @Test
    public void profileLimits()
    {
        double budget = 8.0;
        TrcMotorModel.Fit noGravity = new TrcMotorModel.Fit(KS, KV, KA, 0.0, 1.0, 0.0, 100);
        TrcMotorModel.ProfileLimits limits = TrcMotorModel.profileLimits(noGravity, budget, 0.0, 0.0, 0.75);

        assertNotNull(limits);
        assertEquals(0.75*(budget - KS)/KV, limits.maxVelocity, 1.0e-9);
        assertEquals(0.25*(budget - KS)/KA, limits.maxAcceleration, 1.0e-9);
        assertEquals((budget + KS)/KA, limits.maxDeceleration, 1.0e-9);
        assertEquals(limits.maxVelocity, limits.negMaxVelocity, 1.0e-9);
        assertEquals(limits.maxDeceleration, limits.negMaxDeceleration, 1.0e-9);

        TrcMotorModel.Fit elevator = new TrcMotorModel.Fit(KS, KV, KA, KG, 1.0, 0.0, 100);
        limits = TrcMotorModel.profileLimits(elevator, budget, 1.0, 1.0, 0.75);
        assertNotNull(limits);
        assertEquals(0.75*(budget - KS - KG)/KV, limits.maxVelocity, 1.0e-9);
        assertEquals(0.75*(budget - KS + KG)/KV, limits.negMaxVelocity, 1.0e-9);
        assertEquals((budget + KS + KG)/KA, limits.maxDeceleration, 1.0e-9);
        assertEquals((budget + KS - KG)/KA, limits.negMaxDeceleration, 1.0e-9);
        assertTrue(limits.negMaxVelocity > limits.maxVelocity);
        TrcTrapezoidProfile profile = limits.createProfile();
        profile.start(0.0, 0.0, 300.0);
        checkWithinBudget(elevator, profile, 1.0, budget);
        profile.start(300.0, 0.0, 0.0);
        checkWithinBudget(elevator, profile, 1.0, budget);

        // Arm over a range that includes horizontal: g from cos(60) to 1, each limit at its worst g.
        TrcMotorModel.Fit arm = new TrcMotorModel.Fit(KS, KV, KA, KG, 1.0, 0.0, 100);
        limits = TrcMotorModel.profileLimits(arm, budget, 0.5, 1.0, 0.75);
        assertNotNull(limits);
        profile = limits.createProfile();
        for (double g: new double[] {0.5, 1.0})
        {
            profile.start(0.0, 0.0, 300.0);
            checkWithinBudget(arm, profile, g, budget);
            profile.start(300.0, 0.0, 0.0);
            checkWithinBudget(arm, profile, g, budget);
        }

        assertNull(TrcMotorModel.profileLimits(elevator, KS + KG, 1.0, 1.0, 0.75));
        assertNull(TrcMotorModel.profileLimits(new TrcMotorModel.Fit(KS, KV, 0.0, 0.0, 1.0, 0.0, 100), budget,
                                               0.0, 0.0, 0.75));
    }   //profileLimits

}   //class TrcMotorModelTest
