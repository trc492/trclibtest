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

package trclib.motor;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.lang.reflect.Method;

import trclib.controller.TrcTrapezoidProfile;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements JUnit tests for TrcMotor's software position PID with a motion profile (TrcTrapezoidProfile),
 * on a simulated mechanism (friction, viscous drag, inertia) driven by a SimMotor: the PID follows the profile's set
 * points in both directions without overshooting, the completion event comes only after the profile ends, a target
 * change in the middle of a move keeps the velocity set point continuous, direction-dependent limits apply, and a
 * suspended profile is not used. The PID control task normally runs on the output thread; here it is called directly
 * every CONTROL_INTERVAL of simulated time.
 */
public class TrcMotorTest
{
    // Mechanism model in power units: power = kS*sign(v) + kV*v + kA*a.
    private static final double KS = 0.04;
    private static final double KV = 0.004;
    private static final double KA = 0.0004;
    private static final double CONTROL_INTERVAL = 0.01;
    private static final double TOLERANCE = 1.0;
    private static final double MAX_VEL = 180.0;
    private static final double MAX_ACCEL = 720.0;
    private static final double MAX_DECEL = 540.0;

    private long nanoTime = 0;
    private double velocity = 0.0;
    private SimMotor motor;
    private Method pidCtrlTask;
    // Collected by run: the range of positions and of profiled velocities, and the largest velocity set point change
    // between control loops.
    private double minPos, maxPos, minVel, maxVel, maxVelStep;

    /**
     * This method makes TrcTimer use the simulated time and creates the motor with a position PID whose feedforward
     * matches the model, and a motion profile.
     *
     * @throws NoSuchMethodException if the PID control task method is not found.
     */
    @BeforeEach
    public void setUp() throws NoSuchMethodException
    {
        nanoTime = 0;
        velocity = 0.0;
        TrcTimer.setPlatformTimeSource(() -> nanoTime);
        motor = new SimMotor("motor");
        motor.setPositionPidParameters(
            new TrcMotor.PidParams()
                .setPidCoefficients(0.03, 0.0, 0.0008)
                .setFFCoefficients(KS, KV, KA)
                .setPidControlParams(TOLERANCE, 0.1, true),
            null);
        motor.enableMotionProfile(new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL, MAX_DECEL));
        pidCtrlTask = TrcMotor.class.getDeclaredMethod(
            "pidCtrlTask", TrcTaskMgr.TaskType.class, TrcRobot.RunMode.class, boolean.class);
        pidCtrlTask.setAccessible(true);
    }   //setUp

    /**
     * This method stops the motor and makes TrcTimer use the system time again.
     */
    @AfterEach
    public void tearDown()
    {
        motor.cancel();
        TrcTimer.setPlatformTimeSource(System::nanoTime);
    }   //tearDown

    /**
     * This method runs the simulation: the physics every millisecond, the PID control task every CONTROL_INTERVAL,
     * collecting the position and profiled velocity ranges and the largest velocity set point step.
     *
     * @param seconds specifies the simulated time to run.
     * @param event specifies an event to watch, null if none.
     * @return time in seconds when the event was signaled, -1 if it wasn't.
     * @throws Exception if the PID control task can't be called.
     */
    private double run(double seconds, TrcEvent event) throws Exception
    {
        double startTime = TrcTimer.getCurrentTime();
        double signaledTime = -1.0;
        double prevVel = motor.getProfiledPositionVelocity();
        int steps = (int) Math.round(seconds/CONTROL_INTERVAL);

        minPos = maxPos = motor.getPosition();
        minVel = maxVel = maxVelStep = 0.0;
        for (int i = 0; i < steps; i++)
        {
            for (int ms = 0; ms < (int) Math.round(CONTROL_INTERVAL*1000.0); ms++)
            {
                double power = motor.getMotorPower();

                if (Math.abs(velocity) < 1.0e-3 && Math.abs(power) <= KS)
                {
                    velocity = 0.0;
                }
                else
                {
                    double direction = Math.abs(velocity) < 1.0e-3? Math.signum(power): Math.signum(velocity);
                    velocity += (power - KS*direction - KV*velocity)/KA*0.001;
                }
                motor.position += velocity*0.001;
                nanoTime += 1000000L;
            }
            pidCtrlTask.invoke(motor, TrcTaskMgr.TaskType.OUTPUT_TASK, TrcRobot.RunMode.TELEOP_MODE, false);
            double profiledVel = motor.getProfiledPositionVelocity();
            minPos = Math.min(minPos, motor.getPosition());
            maxPos = Math.max(maxPos, motor.getPosition());
            minVel = Math.min(minVel, profiledVel);
            maxVel = Math.max(maxVel, profiledVel);
            maxVelStep = Math.max(maxVelStep, Math.abs(profiledVel - prevVel));
            prevVel = profiledVel;
            if (event != null && signaledTime < 0.0 && event.isSignaled())
            {
                signaledTime = TrcTimer.getCurrentTime() - startTime;
            }
        }

        return signaledTime;
    }   //run

    /**
     * This method tests a profiled move in the positive direction: the velocity set point cruises at the maximum
     * velocity and never points backward, the move doesn't overshoot, the completion event comes after the profile
     * ends, and the PID target is the final target (not the moving set point).
     *
     * @throws Exception if the PID control task can't be called.
     */
    @Test
    public void profiledMovePositive() throws Exception
    {
        TrcEvent event = new TrcEvent("event");
        TrcTrapezoidProfile profile = new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL, MAX_DECEL);
        profile.start(0.0, 0.0, 90.0);
        motor.setPosition(0.0, 90.0, true, null, event, 0.0);

        assertEquals(90.0, motor.getPidTarget(), 1.0e-9);
        double signaledTime = run(2.5, event);
        assertTrue(
            signaledTime >= profile.getTotalTime(), "signaled at " + signaledTime + " < " + profile.getTotalTime());
        assertEquals(MAX_VEL, maxVel, 1.0e-6);
        assertEquals(0.0, minVel, 1.0e-9);
        assertTrue(maxPos <= 90.0 + TOLERANCE, "overshoot to " + maxPos);
        assertEquals(90.0, motor.getPosition(), TOLERANCE);
    }   //profiledMovePositive

    /**
     * This method tests a profiled move in the negative direction: the velocity set point is negative (so the
     * FeedForward pushes toward the target), the move doesn't overshoot and reaches the target.
     *
     * @throws Exception if the PID control task can't be called.
     */
    @Test
    public void profiledMoveNegative() throws Exception
    {
        motor.position = 45.0;
        motor.setPosition(-90.0, true);
        run(2.5, null);

        assertEquals(-MAX_VEL, minVel, 1.0e-6);
        assertEquals(0.0, maxVel, 1.0e-9);
        assertTrue(minPos >= -90.0 - TOLERANCE, "overshoot to " + minPos);
        assertEquals(-90.0, motor.getPosition(), TOLERANCE);
    }   //profiledMoveNegative

    /**
     * This method tests a target change in the middle of a move, reversing it: the velocity set point stays
     * continuous (it decelerates, then turns around) and the move reaches the new target.
     *
     * @throws Exception if the PID control task can't be called.
     */
    @Test
    public void retarget() throws Exception
    {
        motor.setPosition(90.0, true);
        run(0.3, null);
        motor.setPosition(-30.0, true);
        run(2.5, null);

        assertTrue(maxVelStep <= MAX_ACCEL*CONTROL_INTERVAL + 1.0e-6, "velocity set point step " + maxVelStep);
        assertEquals(-MAX_VEL, minVel, 1.0e-6);
        assertEquals(-30.0, motor.getPosition(), TOLERANCE);
    }   //retarget

    /**
     * This method tests direction-dependent limits (enableMotionProfile with a profile): the negative direction
     * cruises at its own maximum velocity.
     *
     * @throws Exception if the PID control task can't be called.
     */
    @Test
    public void directionLimits() throws Exception
    {
        motor.enableMotionProfile(
            new TrcTrapezoidProfile(MAX_VEL, MAX_ACCEL, MAX_DECEL).setNegativeDirectionLimits(90.0, 360.0, 360.0));
        motor.setPosition(90.0, true);
        run(2.0, null);
        assertEquals(MAX_VEL, maxVel, 1.0e-6);
        assertEquals(90.0, motor.getPosition(), TOLERANCE);

        motor.setPosition(-30.0, true);
        run(3.0, null);
        assertEquals(-90.0, minVel, 1.0e-6);
        assertEquals(-30.0, motor.getPosition(), TOLERANCE);
    }   //directionLimits

    /**
     * This method tests suspending the motion profile: while suspended a move is plain PID (no profiled velocity),
     * resumed it follows the profile again.
     *
     * @throws Exception if the PID control task can't be called.
     */
    @Test
    public void suspendProfile() throws Exception
    {
        motor.suspendMotionProfile(true);
        assertTrue(motor.isMotionProfileSuspended());
        motor.setPosition(45.0, true);
        run(2.0, null);
        assertEquals(0.0, minVel, 1.0e-9);
        assertEquals(0.0, maxVel, 1.0e-9);
        assertEquals(45.0, motor.getPosition(), TOLERANCE);

        motor.suspendMotionProfile(false);
        motor.setPosition(-45.0, true);
        run(2.0, null);
        assertEquals(-MAX_VEL, minVel, 1.0e-6);
        assertEquals(-45.0, motor.getPosition(), TOLERANCE);
    }   //suspendProfile

}   //class TrcMotorTest
