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

import trclib.controller.TrcPidController;

/**
 * This class implements a simulated motor for the motor and subsystem tests: a TrcMotor whose position is set by the
 * test (the test's physics) and whose power is what the code under test last set. The motor controller methods are
 * no-ops; TrcMotor's own implementations (voltage compensation, software motion profile) are kept. The overrides
 * follow TrcMotorController (see its Javadoc).
 */
public class SimMotor extends TrcMotor
{
    // The motor position, set by the test.
    public double position = 0.0;
    private double power = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     */
    public SimMotor(String instanceName)
    {
        super(instanceName);
    }   //SimMotor

    //
    // Implements TrcMotorController interface.
    //

    @Override
    public void resetFactoryDefault()
    {
    }   //resetFactoryDefault

    @Override
    public double getBusVoltage()
    {
        return 0.0;
    }   //getBusVoltage

    @Override
    public void setCurrentLimit(double currentLimit, double triggerThresholdCurrent, double triggerThresholdTime)
    {
    }   //setCurrentLimit

    @Override
    public void setStatorCurrentLimit(double currentLimit)
    {
    }   //setStatorCurrentLimit

    @Override
    public void setCloseLoopRampRate(double rampTime)
    {
    }   //setCloseLoopRampRate

    @Override
    public void setOpenLoopRampRate(double rampTime)
    {
    }   //setOpenLoopRampRate

    @Override
    public void setBrakeModeEnabled(boolean enabled)
    {
    }   //setBrakeModeEnabled

    @Override
    public void enableMotorRevLimitSwitch(boolean normalClose)
    {
    }   //enableMotorRevLimitSwitch

    @Override
    public void enableMotorFwdLimitSwitch(boolean normalClose)
    {
    }   //enableMotorFwdLimitSwitch

    @Override
    public void disableMotorRevLimitSwitch()
    {
    }   //disableMotorRevLimitSwitch

    @Override
    public void disableMotorFwdLimitSwitch()
    {
    }   //disableMotorFwdLimitSwitch

    @Override
    public boolean isMotorRevLimitSwitchEnabled()
    {
        return false;
    }   //isMotorRevLimitSwitchEnabled

    @Override
    public boolean isMotorFwdLimitSwitchEnabled()
    {
        return false;
    }   //isMotorFwdLimitSwitchEnabled

    @Override
    public void setMotorRevLimitSwitchInverted(boolean inverted)
    {
    }   //setMotorRevLimitSwitchInverted

    @Override
    public void setMotorFwdLimitSwitchInverted(boolean inverted)
    {
    }   //setMotorFwdLimitSwitchInverted

    @Override
    public boolean isMotorRevLimitSwitchActive()
    {
        return false;
    }   //isMotorRevLimitSwitchActive

    @Override
    public boolean isMotorFwdLimitSwitchActive()
    {
        return false;
    }   //isMotorFwdLimitSwitchActive

    @Override
    public void setMotorRevSoftPositionLimit(Double limit)
    {
    }   //setMotorRevSoftPositionLimit

    @Override
    public void setMotorFwdSoftPositionLimit(Double limit)
    {
    }   //setMotorFwdSoftPositionLimit

    @Override
    public void setMotorPositionSensorInverted(boolean inverted)
    {
    }   //setMotorPositionSensorInverted

    @Override
    public boolean isMotorPositionSensorInverted()
    {
        return false;
    }   //isMotorPositionSensorInverted

    @Override
    public void resetMotorPosition(double position)
    {
    }   //resetMotorPosition

    @Override
    public void setMotorInverted(boolean inverted)
    {
    }   //setMotorInverted

    @Override
    public boolean isMotorInverted()
    {
        return false;
    }   //isMotorInverted

    @Override
    public void setMotorPower(double power)
    {
        this.power = power;
    }   //setMotorPower

    @Override
    public double getMotorPower()
    {
        return power;
    }   //getMotorPower

    @Override
    public void setMotorVelocity(double velocity, double acceleration, double feedForward)
    {
    }   //setMotorVelocity

    @Override
    public double getMotorVelocity()
    {
        return 0.0;
    }   //getMotorVelocity

    @Override
    public void setMotorPosition(double position, Double powerLimit, double velocity, double feedForward)
    {
    }   //setMotorPosition

    @Override
    public double getMotorPosition()
    {
        return position;
    }   //getMotorPosition

    @Override
    public void setMotorCurrent(double current)
    {
    }   //setMotorCurrent

    @Override
    public double getMotorCurrent()
    {
        return 0.0;
    }   //getMotorCurrent

    @Override
    public void setMotorVelocityPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
    {
    }   //setMotorVelocityPidCoefficients

    @Override
    public TrcPidController.PidCoefficients getMotorVelocityPidCoefficients()
    {
        return null;
    }   //getMotorVelocityPidCoefficients

    @Override
    public void setMotorPositionPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
    {
    }   //setMotorPositionPidCoefficients

    @Override
    public TrcPidController.PidCoefficients getMotorPositionPidCoefficients()
    {
        return null;
    }   //getMotorPositionPidCoefficients

    @Override
    public void setMotorCurrentPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
    {
    }   //setMotorCurrentPidCoefficients

    @Override
    public TrcPidController.PidCoefficients getMotorCurrentPidCoefficients()
    {
        return null;
    }   //getMotorCurrentPidCoefficients

    @Override
    public void setMotorVelocityFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
    {
    }   //setMotorVelocityFFCoefficients

    @Override
    public TrcPidController.FFCoefficients getMotorVelocityFFCoefficients()
    {
        return null;
    }   //getMotorVelocityFFCoefficients

    @Override
    public void setMotorPositionFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
    {
    }   //setMotorPositionFFCoefficients

    @Override
    public TrcPidController.FFCoefficients getMotorPositionFFCoefficients()
    {
        return null;
    }   //getMotorPositionFFCoefficients

    @Override
    public void setMotorCurrentFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
    {
    }   //setMotorCurrentFFCoefficients

    @Override
    public TrcPidController.FFCoefficients getMotorCurrentFFCoefficients()
    {
        return null;
    }   //getMotorCurrentFFCoefficients

}   //class SimMotor
