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

package trclib.subsystem;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.lang.reflect.Method;

import trclib.motor.SimMotor;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements JUnit tests for TrcDifferentialMotorWrist on a simulated wrist: two SimMotors whose positions
 * come from a physics model of the tilt and rotate axes (friction, viscous drag, inertia, gravity on tilt), driven by
 * the motor powers through the differential. The wrist's control task normally runs on the output thread; here it is
 * called directly every CONTROL_INTERVAL of simulated time (TrcTimer's platform time source), with the physics
 * stepped every millisecond in between. The tests cover the kinematics, moves with and without motion profiles,
 * holding against gravity, a null axis keeping its target, limits, the position sync requirement, the timeout, a
 * command replacing another, power control and cancel.
 */
public class TrcDifferentialMotorWristTest
{
    // Axis model in power units: power = kS*sign(v) + kV*v + kA*a + kG*cos(tilt) (tilt only).
    private static final double KS = 0.04;
    private static final double KV = 0.004;
    private static final double KA = 0.0004;
    private static final double KG = 0.15;
    private static final double CONTROL_INTERVAL = 0.01;
    private static final double TOLERANCE = 1.0;

    private long nanoTime = 0;
    private double tilt, tiltVel, rotate, rotateVel;
    private double rotateScale;
    private SimMotor motor1, motor2;
    private TrcDifferentialMotorWrist wrist;
    private Method controlTask;

    /**
     * This method makes TrcTimer use the simulated time and resets the simulated wrist.
     *
     * @throws NoSuchMethodException if the control task method is not found.
     */
    @BeforeEach
    public void setUp() throws NoSuchMethodException
    {
        nanoTime = 0;
        TrcTimer.setPlatformTimeSource(() -> nanoTime);
        tilt = tiltVel = rotate = rotateVel = 0.0;
        motor1 = new SimMotor("motor1");
        motor2 = new SimMotor("motor2");
        controlTask = TrcDifferentialMotorWrist.class.getDeclaredMethod(
            "controlTask", TrcTaskMgr.TaskType.class, TrcRobot.RunMode.class, boolean.class);
        controlTask.setAccessible(true);
    }   //setUp

    /**
     * This method stops the wrist and makes TrcTimer use the system time again.
     */
    @AfterEach
    public void tearDown()
    {
        if (wrist != null)
        {
            wrist.cancel();
            wrist = null;
        }
        TrcTimer.setPlatformTimeSource(System::nanoTime);
    }   //tearDown

    /**
     * This method creates the wrist with the test gains (feedforward matching the model), limits of +/-90 tilt and
     * +/-180 rotate, and gravity compensation.
     *
     * @param useProfile specifies true to enable the motion profiles.
     * @param scale specifies the rotate scale.
     * @param syncRequired specifies true if the position must be synced before position control.
     */
    private void createWrist(boolean useProfile, double scale, boolean syncRequired)
    {
        TrcDifferentialMotorWrist.WristParams params = new TrcDifferentialMotorWrist.WristParams()
            .setTiltPidParams(createPidParams())
            .setRotatePidParams(createPidParams())
            .setRotateScale(scale)
            .setTiltGravityComp(KG, 0.0, null)
            .setPositionLimits(-90.0, 90.0, -180.0, 180.0)
            .setPositionSyncRequired(syncRequired);

        if (useProfile)
        {
            params.setTiltMotionProfile(180.0, 720.0).setRotateMotionProfile(360.0, 1440.0);
        }
        rotateScale = scale;
        wrist = new TrcDifferentialMotorWrist("wrist", motor1, motor2, params);
    }   //createWrist

    /**
     * This method creates the axis PID parameters: PD plus feedforward matching the model.
     *
     * @return PID parameters.
     */
    private static TrcMotor.PidParams createPidParams()
    {
        return new TrcMotor.PidParams()
            .setPidCoefficients(0.03, 0.0, 0.0008)
            .setFFCoefficients(KS, KV, KA)
            .setPidControlParams(TOLERANCE, 0.1, true);
    }   //createPidParams

    /**
     * This method returns the acceleration of an axis under a net power, or NaN if static friction holds it.
     *
     * @param power specifies the axis power.
     * @param velocity specifies the axis velocity.
     * @param gravity specifies the gravity load in power units.
     * @return acceleration in degrees per second squared, NaN if the axis stays at rest.
     */
    private static double getAcceleration(double power, double velocity, double gravity)
    {
        double net = power - gravity;
        double accel;

        if (Math.abs(velocity) < 1.0e-3 && Math.abs(net) <= KS)
        {
            accel = Double.NaN;
        }
        else
        {
            double direction = Math.abs(velocity) < 1.0e-3? Math.signum(net): Math.signum(velocity);
            accel = (net - KS*direction - KV*velocity)/KA;
        }

        return accel;
    }   //getAcceleration

    /**
     * This method runs the simulation: the physics every millisecond, the wrist control task every CONTROL_INTERVAL.
     * Each axis gets the average (tilt) or half difference (rotate) of the motor powers.
     *
     * @param seconds specifies the simulated time to run.
     * @param event specifies an event to watch, null if none.
     * @return time in seconds when the event was signaled, -1 if it wasn't.
     * @throws Exception if the control task can't be called.
     */
    private double run(double seconds, TrcEvent event) throws Exception
    {
        double startTime = TrcTimer.getCurrentTime();
        double signaledTime = -1.0;
        int steps = (int) Math.round(seconds/CONTROL_INTERVAL);

        for (int i = 0; i < steps; i++)
        {
            for (int ms = 0; ms < (int) Math.round(CONTROL_INTERVAL*1000.0); ms++)
            {
                double power1 = motor1.getMotorPower(), power2 = motor2.getMotorPower();
                double tiltAccel = getAcceleration(
                    (power1 + power2)/2.0, tiltVel, KG*Math.cos(Math.toRadians(tilt)));
                double rotateAccel = getAcceleration((power1 - power2)/2.0, rotateVel, 0.0);

                tiltVel = Double.isNaN(tiltAccel)? 0.0: tiltVel + tiltAccel*0.001;
                rotateVel = Double.isNaN(rotateAccel)? 0.0: rotateVel + rotateAccel*0.001;
                tilt += tiltVel*0.001;
                rotate += rotateVel*0.001;
                motor1.position = tilt + rotate/rotateScale;
                motor2.position = tilt - rotate/rotateScale;
                nanoTime += 1000000L;
            }
            controlTask.invoke(wrist, TrcTaskMgr.TaskType.OUTPUT_TASK, TrcRobot.RunMode.TELEOP_MODE, false);
            if (event != null && signaledTime < 0.0 && event.isSignaled())
            {
                signaledTime = TrcTimer.getCurrentTime() - startTime;
            }
        }

        return signaledTime;
    }   //run

    /**
     * This method tests the kinematics: the axis positions from the motor positions and back, with a rotate scale.
     */
    @Test
    public void kinematics()
    {
        createWrist(false, 2.0, false);
        motor1.position = 30.0 + 45.0/2.0;
        motor2.position = 30.0 - 45.0/2.0;

        assertEquals(30.0, wrist.getTiltPosition(), 1.0e-9);
        assertEquals(45.0, wrist.getRotatePosition(), 1.0e-9);
        assertEquals(motor1.position, wrist.getMotor1Position(30.0, 45.0), 1.0e-9);
        assertEquals(motor2.position, wrist.getMotor2Position(30.0, 45.0), 1.0e-9);
    }   //kinematics

    /**
     * This method tests a move without motion profiles: both axes reach the target, the event is signaled, and the
     * wrist keeps holding against gravity.
     *
     * @throws Exception if the control task can't be called.
     */
    @Test
    public void moveWithoutProfile() throws Exception
    {
        createWrist(false, 1.0, false);
        TrcEvent event = new TrcEvent("event");
        wrist.setPosition(45.0, 90.0, event, 0.0);

        assertTrue(run(3.0, event) > 0.0);
        assertEquals(45.0, tilt, TOLERANCE);
        assertEquals(90.0, rotate, TOLERANCE);
        assertTrue(wrist.isOnTarget());
        run(2.0, null);
        assertEquals(45.0, tilt, TOLERANCE);
        assertEquals(90.0, rotate, TOLERANCE);
    }   //moveWithoutProfile

    /**
     * This method tests a move with motion profiles and a rotate scale: the event comes after the profiles end (the
     * rotate profile takes about 0.75 s for 180 degrees), and the axes reach the targets.
     *
     * @throws Exception if the control task can't be called.
     */
    @Test
    public void moveWithProfile() throws Exception
    {
        createWrist(true, 1.5, false);
        TrcEvent event = new TrcEvent("event");
        wrist.setPosition(-60.0, -180.0, event, 0.0);

        double signaledTime = run(3.0, event);
        assertTrue(signaledTime >= 0.75, "signaled at " + signaledTime);
        assertEquals(-60.0, tilt, TOLERANCE);
        assertEquals(-180.0, rotate, TOLERANCE);
    }   //moveWithProfile

    /**
     * This method tests a target change in the middle of a profiled move (it continues smoothly to the new target),
     * a null axis keeping its target, and the replaced command's event being canceled.
     *
     * @throws Exception if the control task can't be called.
     */
    @Test
    public void retargetAndNullAxis() throws Exception
    {
        createWrist(true, 1.0, false);
        TrcEvent event1 = new TrcEvent("event1");
        wrist.setPosition(60.0, 90.0, event1, 0.0);
        run(0.2, null);
        TrcEvent event2 = new TrcEvent("event2");
        wrist.setPosition(-30.0, null, event2, 0.0);

        assertTrue(event1.isCanceled());
        assertEquals(90.0, wrist.getRotateTarget(), 1.0e-9);
        assertTrue(run(3.0, event2) > 0.0);
        assertEquals(-30.0, tilt, TOLERANCE);
        assertEquals(90.0, rotate, TOLERANCE);

        TrcEvent event3 = new TrcEvent("event3");
        wrist.setPosition(null, -45.0, event3, 0.0);
        assertTrue(run(3.0, event3) > 0.0);
        assertEquals(-30.0, tilt, TOLERANCE);
        assertEquals(-45.0, rotate, TOLERANCE);
    }   //retargetAndNullAxis

    /**
     * This method tests that targets are clipped to the position limits.
     *
     * @throws Exception if the control task can't be called.
     */
    @Test
    public void targetLimits() throws Exception
    {
        createWrist(false, 1.0, false);
        TrcEvent event = new TrcEvent("event");
        wrist.setPosition(200.0, -500.0, event, 0.0);

        assertEquals(90.0, wrist.getTiltTarget(), 1.0e-9);
        assertEquals(-180.0, wrist.getRotateTarget(), 1.0e-9);
        assertTrue(run(4.0, event) > 0.0);
        assertEquals(90.0, tilt, TOLERANCE);
        assertEquals(-180.0, rotate, TOLERANCE);
    }   //targetLimits

    /**
     * This method tests the position sync requirement: position control is refused (event canceled, no motion) until
     * the position is valid, while power control works.
     *
     * @throws Exception if the control task can't be called.
     */
    @Test
    public void positionSyncRequired() throws Exception
    {
        createWrist(false, 1.0, true);
        TrcEvent event = new TrcEvent("event");
        wrist.setPosition(45.0, 0.0, event, 0.0);

        assertTrue(event.isCanceled());
        assertNull(wrist.getTiltTarget());
        assertFalse(wrist.isPositionValid());
        wrist.setPower(0.3, 0.0);
        run(0.2, null);
        assertTrue(tilt > 1.0);

        wrist.setPositionValid(true);
        event = new TrcEvent("event2");
        wrist.setPosition(45.0, 0.0, event, 0.0);
        assertTrue(run(3.0, event) > 0.0);
        assertEquals(45.0, tilt, TOLERANCE);
    }   //positionSyncRequired

    /**
     * This method tests the timeout: the event is signaled when it expires and the wrist keeps going to the target.
     *
     * @throws Exception if the control task can't be called.
     */
    @Test
    public void timeout() throws Exception
    {
        createWrist(true, 1.0, false);
        TrcEvent event = new TrcEvent("event");
        wrist.setPosition(80.0, 170.0, event, 0.2);

        double signaledTime = run(0.5, event);
        assertEquals(0.2, signaledTime, CONTROL_INTERVAL + 1.0e-6);
        assertEquals(80.0, wrist.getTiltTarget(), 1.0e-9);
        run(3.0, null);
        assertEquals(80.0, tilt, TOLERANCE);
        assertEquals(170.0, rotate, TOLERANCE);
    }   //timeout

    /**
     * This method tests power control: the axis powers mix into the motor powers (scaled down together when a motor
     * would saturate), an axis stops powering at its limit, and cancel sets both motors to zero power.
     *
     * @throws Exception if the control task can't be called.
     */
    @Test
    public void powerControl() throws Exception
    {
        createWrist(false, 1.0, false);
        // Rotate only at tilt 0: gravity compensation is KG on both motors.
        wrist.setPower(0.0, 0.5);
        run(CONTROL_INTERVAL, null);
        assertEquals(KG + 0.5, motor1.getMotorPower(), 0.01);
        assertEquals(KG - 0.5, motor2.getMotorPower(), 0.01);
        // Saturated: both scaled by the same factor, so the tilt/rotate ratio is kept.
        wrist.setPower(0.85, 0.5);
        run(CONTROL_INTERVAL, null);
        double power1 = motor1.getMotorPower(), power2 = motor2.getMotorPower();
        assertEquals(1.0, Math.max(Math.abs(power1), Math.abs(power2)), 1.0e-9);
        assertEquals(wrist.getRotatePower()/wrist.getTiltPower(), (power1 - power2)/(power1 + power2), 1.0e-9);
        // Driving rotate down until it passes the limit: then it stops powering.
        wrist.setPower(0.0, -0.6);
        run(3.0, null);
        assertTrue(rotate <= -180.0);
        assertEquals(0.0, wrist.getRotatePower(), 1.0e-9);

        wrist.cancel();
        assertEquals(0.0, motor1.getMotorPower(), 1.0e-9);
        assertEquals(0.0, motor2.getMotorPower(), 1.0e-9);
        run(0.1, null);
        assertEquals(0.0, motor1.getMotorPower(), 1.0e-9);
    }   //powerControl

}   //class TrcDifferentialMotorWristTest
