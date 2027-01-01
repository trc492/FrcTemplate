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

package teamcode.subsystems;

import frclib.motor.FrcServoActuator;
import teamcode.RobotParams;
import trclib.motor.TrcServo;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements a Servo Latch Subsystem: a servo that moves between two positions, latched and unlatched
 * (TogglePos). Analog control speed controls the latch, e.g. to find its positions.
 * <p>
 * Positions are physical (degrees), mapped to the servo's logical positions (0 to 1) by the physical and logical
 * ranges: LOGICAL_MIN_POS is the logical position at PHYSICAL_MIN_POS, LOGICAL_MAX_POS at PHYSICAL_MAX_POS.
 * </p>
 * <p>
 * Options (switches in Params): a second servo (follower, e.g. one on each side, mirrored). Turn it on if the robot
 * has it and delete its code if it never will; a switch that stays can turn it off while its hardware isn't built yet
 * or while debugging, and the subsystem still works without it.
 * </p>
 * <p>
 * Tuning (FrcTest Tune Subsystem): the tune item SERVO_NAME finds the logical range. AltFunc+Start selects it, Start
 * button moves the servo to the Dashboard target as a logical position (0 to 1), DpadUp/DpadDown move it to
 * LOGICAL_MAX_POS/LOGICAL_MIN_POS, Back button stops it. Find the logical positions of the two physical ends and copy
 * them into Params.
 * </p>
 */
public class Latch extends TrcSubsystem<Latch.ButtonAction, Latch.AnalogAction>
{
    /**
     * This enum specifies what a gamepad button can do with this subsystem.
     */
    public enum ButtonAction
    {
        TogglePos,
        PresetPosUp,
        PresetPosDown
    }   //enum ButtonAction

    /**
     * This enum specifies what the analog controls of a gamepad can do with this subsystem.
     */
    public enum AnalogAction
    {
        // Input: speed, positive moves it towards PHYSICAL_MAX_POS (see MAX_STEP_RATE).
        Move
    }   //enum AnalogAction

    public static final String SUBSYSTEM_NAME = "Latch";
    private static final boolean NEED_ZERO_CAL = false;

    public static final class Params
    {
        // Second servo moving together with the first (it follows the first).
        private static final boolean HAS_FOLLOWER_SERVO         = false;

        public static final String SERVO_NAME                   = SUBSYSTEM_NAME + ".servo";
        public static final int SERVO_CHANNEL                   = RobotParams.HwConfig.PWM_LATCH_SERVO;
        public static final boolean SERVO_INVERTED              = true;

        // HAS_FOLLOWER_SERVO only.
        public static final String FOLLOWER_SERVO_NAME          = SUBSYSTEM_NAME + ".follower";
        public static final int FOLLOWER_SERVO_CHANNEL          = RobotParams.HwConfig.PWM_LATCH_FOLLOWER;
        public static final boolean FOLLOWER_SERVO_INVERTED     = !SERVO_INVERTED;

        public static final double PHYSICAL_MIN_POS             = 0.0;
        public static final double PHYSICAL_MAX_POS             = 90.0;
        public static final double LOGICAL_MIN_POS              = 0.17;
        public static final double LOGICAL_MAX_POS              = 0.57;
        // Fastest the servo moves under analog (stick) control, in degrees per second: setPower speed controls the
        // servo by stepping its position at power times this rate.
        public static final double MAX_STEP_RATE                = 420.0;
        public static final double LATCHED_POS                  = PHYSICAL_MIN_POS;
        public static final double UNLATCHED_POS                = PHYSICAL_MAX_POS;
        public static final double TURTLE_POS                   = UNLATCHED_POS;
        public static final double POS_PRESET_TOLERANCE         = 1.0;
        public static final double[] posPresets                 = {LATCHED_POS, UNLATCHED_POS};
    }   //class Params

    private final TrcServo servo;
    private double prevPower = 0.0;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    // A servo reports its last commanded position.
    private final TrcDataLog.DoubleEntry posEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pos", "deg");
    private final TrcDataLog.DoubleEntry logicalPosEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/logicalPos", null);

    /**
     * Constructor: Creates an instance of the object.
     */
    public Latch()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL, ButtonAction.class, AnalogAction.class);

        FrcServoActuator.Params servoParams = new FrcServoActuator.Params()
            .setPrimaryServo(Params.SERVO_NAME, Params.SERVO_CHANNEL, Params.SERVO_INVERTED)
            .setPhysicalPosRange(Params.PHYSICAL_MIN_POS, Params.PHYSICAL_MAX_POS)
            .setLogicalPosRange(Params.LOGICAL_MIN_POS, Params.LOGICAL_MAX_POS)
            .setMaxStepRate(Params.MAX_STEP_RATE)
            .setPositionPresets(Params.POS_PRESET_TOLERANCE, Params.posPresets);

        if (Params.HAS_FOLLOWER_SERVO)
        {
            servoParams.setFollowerServo(
                Params.FOLLOWER_SERVO_NAME, Params.FOLLOWER_SERVO_CHANNEL, Params.FOLLOWER_SERVO_INVERTED);
        }

        servo = new FrcServoActuator(servoParams).getServo();
        // Start latched (e.g. holding a preload). The servo moves there when the robot is enabled.
        servo.setPosition(Params.LATCHED_POS);
    }   //Latch

    /**
     * This method returns the created servo.
     *
     * @return created servo.
     */
    public TrcServo getServo()
    {
        return servo;
    }   //getServo

    /**
     * This method checks if the latch is latched (its last commanded position).
     *
     * @return true if latched, false otherwise.
     */
    public boolean isLatched()
    {
        return servo.getPosition() == Params.LATCHED_POS;
    }   //isLatched

    /**
     * This method latches or unlatches the latch.
     *
     * @param latched specifies true to latch, false to unlatch.
     */
    public void setLatched(boolean latched)
    {
        servo.setPosition(latched? Params.LATCHED_POS: Params.UNLATCHED_POS);
    }   //setLatched

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        servo.cancel();
    }   //cancel

    /**
     * This method starts zero calibrate of the subsystem.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        // Servos don't need zero calibration.
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        servo.setPosition(Params.TURTLE_POS);
    }   //resetState

    /**
     * This method performs a button action.
     *
     * @param action specifies the button action to perform.
     * @param pressed specifies true to start the action, false to end it.
     */
    @Override
    public void subsystemAction(ButtonAction action, boolean pressed)
    {
        switch (action)
        {
            case TogglePos:
                setLatched(!isLatched());
                servo.tracer.traceInfo(instanceName, ">>>>> Toggle Latch: latched=" + isLatched());
                break;

            case PresetPosUp:
                servo.presetPositionUp(null);
                servo.tracer.traceInfo(instanceName, ">>>>> Latch preset position up.");
                break;

            case PresetPosDown:
                servo.presetPositionDown(null);
                servo.tracer.traceInfo(instanceName, ">>>>> Latch preset position down.");
                break;
        }
    }   //subsystemAction

    /**
     * This method performs an analog action. The stick speed controls the servo.
     *
     * @param action specifies the analog action to perform.
     * @param inputs specifies the values of the analog controls in the order described by the action.
     */
    @Override
    public void subsystemControl(AnalogAction action, double... inputs)
    {
        double power = inputs[0];

        if (power != prevPower)
        {
            servo.setPower(power);
            prevPower = power;
        }
    }   //subsystemControl

    /**
     * This method is called to move the tune item: GoToTarget moves the servo to the Dashboard target as a logical
     * position, NextTargetUp/NextTargetDown to LOGICAL_MAX_POS/LOGICAL_MIN_POS, Stop stops it.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.SERVO_NAME))
        {
            switch (action)
            {
                case GoToTarget:
                    servo.setLogicalPosition(getTuneTarget());
                    break;

                case NextTargetUp:
                case NextTargetDown:
                    double target = action == TuneAction.NextTargetUp? Params.LOGICAL_MAX_POS: Params.LOGICAL_MIN_POS;
                    servo.setLogicalPosition(target);
                    dashboard.putNumber(DBKEY_TUNE_TARGET, target);
                    break;

                case Stop:
                    servo.cancel();
                    break;
            }
            servo.tracer.traceInfo(
                instanceName, "Tune %s: action=%s, target=%.3f", tuneItemName, action, getTuneTarget());
        }
    }   //tuneSubsystem

    /**
     * This method publishes the NetworkTable entries for the subsystem to the Dashboard.
     */
    @Override
    public void publishToDashboard()
    {
        // The status is displayed in updateStatus.
    }   //publishToDashboard

    /**
     * This method appends the servo state to its data log entries.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        posEntry.append(servo.getPosition());
        logicalPosEntry.append(servo.getLogicalPosition());
    }   //updateDataLog

    /**
     * This method update the dashboard with the subsystem status, from the data log entries (updateDataLog).
     *
     * @param lineNum specifies the starting line number to print the subsystem status.
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     * @return updated line number for the next subsystem to print.
     */
    @Override
    public int updateStatus(int lineNum, boolean slowLoop)
    {
        if (slowLoop)
        {
            dashboard.displayPrintf(
                lineNum, "%s: pos=%.3f, logicalPos=%.3f, latched=%s",
                SUBSYSTEM_NAME, posEntry.getLastValue(), logicalPosEntry.getLastValue(), isLatched());
        }

        return lineNum + 1;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard: the logical
     * position the servo is at, as the starting target.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.SERVO_NAME))
        {
            dashboard.putNumber(DBKEY_TUNE_TARGET, servo.getLogicalPosition());
        }
    }   //updateParamsToDashboard

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item. A servo has none: the target is
     * applied by tuneSubsystem.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
    }   //updateParamsFromDashboard

}   //class Latch
