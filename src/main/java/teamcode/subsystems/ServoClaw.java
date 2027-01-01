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

import frclib.sensor.FrcRevColorSensorV3;
import frclib.subsystem.FrcServoClaw;
import teamcode.RobotParams;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.sensor.TrcTriggerThresholdRange;
import trclib.subsystem.TrcServoClaw;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements a Servo Claw Subsystem: one or two servos (e.g. a left and a right claw, mirrored) open and
 * close the claw (TogglePos). With a sensor that detects the game element, auto grab (ToggleAutoGrab) closes the claw
 * by itself when the element is in it.
 * <p>
 * Options (switches in Params): a second servo (follower), and the sensor that detects the game element
 * (CLAW_SENSOR: none, the proximity reading of a REV Color Sensor V3, an analog input, or a digital input such as a
 * beam break or limit switch). Any other distance sensor works like the color sensor: give the claw a method that reads
 * it (see getSensorData). Set the ones the robot has and delete the code of the ones it never will; a switch
 * that stays can turn a feature off while its hardware isn't built yet or while debugging, and the claw still works
 * without it (no auto grab without a sensor).
 * </p>
 * <p>
 * Tuning (FrcTest Tune Subsystem): the tune item SERVO_NAME finds the open and close positions. AltFunc+Start selects
 * it, Start button moves the claw to the Dashboard target, DpadUp/DpadDown move it to OPEN_POS/CLOSE_POS, Back button
 * stops it. Copy the positions into Params.
 * </p>
 */
public class ServoClaw extends TrcSubsystem<ServoClaw.ButtonAction, TrcSubsystem.NoAction>
{
    /**
     * This enum specifies what a gamepad button can do with this subsystem.
     */
    public enum ButtonAction
    {
        ToggleAutoGrab,
        TogglePos
    }   //enum ButtonAction

    public static final String SUBSYSTEM_NAME = "ServoClaw";
    private static final boolean NEED_ZERO_CAL = false;

    /**
     * This enum specifies the sensor that detects the game element in the claw.
     */
    public enum ClawSensor
    {
        // No sensor: no auto grab.
        None,
        // REV Color Sensor V3 on an I2C port: the element is in the claw when the proximity reading (0 to 2047, larger
        // when closer) is in the trigger range.
        ColorSensor,
        // Analog input (e.g. an analog distance or proximity sensor): the element is in the claw when the value is in
        // the trigger range.
        AnalogInput,
        // Digital input (e.g. a beam break or a limit switch): the element is in the claw when it is active.
        DigitalInput
    }   //enum ClawSensor

    public static final class Params
    {
        // Second servo moving together with the first (it follows the first).
        private static final boolean HAS_FOLLOWER_SERVO         = true;
        // The sensor that detects the game element in the claw.
        private static final ClawSensor CLAW_SENSOR             = ClawSensor.DigitalInput;

        public static final String SERVO_NAME                   = SUBSYSTEM_NAME + ".leftClaw";
        public static final int SERVO_CHANNEL                   = RobotParams.HwConfig.PWM_CLAW_SERVO;
        public static final boolean SERVO_INVERTED              = false;

        // HAS_FOLLOWER_SERVO only.
        public static final String FOLLOWER_SERVO_NAME          = SUBSYSTEM_NAME + ".rightClaw";
        public static final int FOLLOWER_SERVO_CHANNEL          = RobotParams.HwConfig.PWM_CLAW_FOLLOWER;
        public static final boolean FOLLOWER_SERVO_INVERTED     = !SERVO_INVERTED;

        // CLAW_SENSOR other than None.
        public static final String SENSOR_NAME                  = SUBSYSTEM_NAME + ".sensor";
        // ColorSensor (proximity) and AnalogInput (volts): the element is in the claw while the value stays between the
        // thresholds for TRIGGER_SETTLING_TIME seconds.
        public static final int ANALOG_SENSOR_CHANNEL           = RobotParams.HwConfig.AIN_CLAW_SENSOR;
        public static final double LOWER_TRIGGER_THRESHOLD      = 2.0;
        public static final double UPPER_TRIGGER_THRESHOLD      = 3.0;
        public static final double TRIGGER_SETTLING_TIME        = 0.1;
        // DigitalInput: true if the input reads false with the element in the claw.
        public static final int DIGITAL_SENSOR_CHANNEL          = RobotParams.HwConfig.DIO_CLAW_SENSOR;
        public static final boolean DIGITAL_TRIGGER_INVERTED    = false;

        // Servo positions (0 to 1), and the time in seconds the claw takes to open or close fully.
        public static final double OPEN_POS                     = 0.2;
        public static final double OPEN_TIME                    = 0.5;
        public static final double CLOSE_POS                    = 0.55;
        public static final double CLOSE_TIME                   = 0.5;
    }   //class Params

    private final FrcRevColorSensorV3 colorSensor;
    private final TrcServoClaw claw;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    private final TrcDataLog.DoubleEntry posEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pos", null);
    private final TrcDataLog.BooleanEntry hasObjectEntry = new TrcDataLog.BooleanEntry(SUBSYSTEM_NAME + "/hasObject");
    private final TrcDataLog.DoubleEntry sensorEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/sensor", null);

    /**
     * Constructor: Creates an instance of the object.
     */
    public ServoClaw()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL, ButtonAction.class, NoAction.class);

        FrcServoClaw.Params clawParams = new FrcServoClaw.Params()
            .setPrimaryServo(Params.SERVO_NAME, Params.SERVO_CHANNEL, Params.SERVO_INVERTED)
            .setOpenCloseParams(Params.OPEN_POS, Params.OPEN_TIME, Params.CLOSE_POS, Params.CLOSE_TIME);

        if (Params.HAS_FOLLOWER_SERVO)
        {
            clawParams.setFollowerServo(
                Params.FOLLOWER_SERVO_NAME, Params.FOLLOWER_SERVO_CHANNEL, Params.FOLLOWER_SERVO_INVERTED);
        }

        switch (Params.CLAW_SENSOR)
        {
            case ColorSensor:
                // The claw reads the sensor through getSensorData.
                colorSensor = new FrcRevColorSensorV3(Params.SENSOR_NAME);
                clawParams.setAnalogSourceTrigger(Params.SENSOR_NAME, this::getSensorData, createTriggerParams());
                break;

            case AnalogInput:
                colorSensor = null;
                clawParams.setAnalogInputTrigger(
                    Params.SENSOR_NAME, Params.ANALOG_SENSOR_CHANNEL, createTriggerParams());
                break;

            case DigitalInput:
                colorSensor = null;
                clawParams.setDigitalInputTrigger(
                    Params.SENSOR_NAME, Params.DIGITAL_SENSOR_CHANNEL, Params.DIGITAL_TRIGGER_INVERTED);
                break;

            case None:
            default:
                colorSensor = null;
                break;
        }

        claw = new FrcServoClaw(SUBSYSTEM_NAME, clawParams).getClaw();
        claw.open();
    }   //ServoClaw

    /**
     * This method returns the created claw.
     *
     * @return created claw.
     */
    public TrcServoClaw getClaw()
    {
        return claw;
    }   //getClaw

    /**
     * This method creates the trigger range of an analog sensor (ColorSensor, AnalogInput): the element is in the claw
     * while the value stays between the thresholds for the settling time.
     *
     * @return trigger parameters.
     */
    private static TrcTriggerThresholdRange.TriggerParams createTriggerParams()
    {
        return new TrcTriggerThresholdRange.TriggerParams(
            Params.LOWER_TRIGGER_THRESHOLD, Params.UPPER_TRIGGER_THRESHOLD, Params.TRIGGER_SETTLING_TIME);
    }   //createTriggerParams

    /**
     * This method reads the color sensor (CLAW_SENSOR ColorSensor).
     *
     * @return proximity reading, larger when closer.
     */
    private double getSensorData()
    {
        return colorSensor.getProximity();
    }   //getSensorData

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        claw.cancel();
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
        // Don't move the claw: it may be holding a game element.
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
            case ToggleAutoGrab:
                if (Params.CLAW_SENSOR == ClawSensor.None)
                {
                    claw.tracer.traceWarn(instanceName, "AutoGrab needs a claw sensor.");
                }
                else if (claw.isAutoActive() || claw.hasObject())
                {
                    claw.cancel();
                    claw.open();
                    claw.tracer.traceInfo(instanceName, ">>>>> Canceling AutoGrab.");
                }
                else
                {
                    claw.autoGrab(null, 0.0, null, 0.0);
                    claw.tracer.traceInfo(instanceName, ">>>>> Enabling AutoGrab.");
                }
                break;

            case TogglePos:
                if (claw.isClosed())
                {
                    claw.open();
                    claw.tracer.traceInfo(instanceName, ">>>>> Opening claw.");
                }
                else
                {
                    claw.close();
                    claw.tracer.traceInfo(instanceName, ">>>>> Closing claw.");
                }
                break;
        }
    }   //subsystemAction

    /**
     * This method performs an analog action.
     *
     * @param action specifies the analog action to perform.
     * @param inputs specifies the values of the analog controls in the order described by the action.
     */
    @Override
    public void subsystemControl(NoAction action, double... inputs)
    {
        // The claw has no analog control.
    }   //subsystemControl

    /**
     * This method is called to move the tune item: GoToTarget moves the claw to the Dashboard target,
     * NextTargetUp/NextTargetDown to OPEN_POS/CLOSE_POS, Stop stops it.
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
                    claw.setPosition(null, 0.0, getTuneTarget(), null, 0.0);
                    break;

                case NextTargetUp:
                case NextTargetDown:
                    double target = action == TuneAction.NextTargetUp? Params.OPEN_POS: Params.CLOSE_POS;
                    claw.setPosition(null, 0.0, target, null, 0.0);
                    dashboard.putNumber(DBKEY_TUNE_TARGET, target);
                    break;

                case Stop:
                    claw.cancel();
                    break;
            }
            claw.tracer.traceInfo(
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
     * This method appends the claw state to its data log entries.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        posEntry.append(claw.getPosition());
        hasObjectEntry.append(claw.hasObject());
        if (slowLoop && Params.CLAW_SENSOR != ClawSensor.None)
        {
            sensorEntry.append(claw.getSensorValue());
        }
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
                lineNum, "%s: pos=%.3f, closed=%s, hasObject=%s, sensor=%.3f, autoActive=%s",
                SUBSYSTEM_NAME, posEntry.getLastValue(), claw.isClosed(), hasObjectEntry.getLastValue(),
                sensorEntry.getLastValue(), claw.isAutoActive());
        }

        return lineNum + 1;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard: the position the
     * claw is at, as the starting target.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.SERVO_NAME))
        {
            dashboard.putNumber(DBKEY_TUNE_TARGET, claw.getPosition());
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

}   //class ServoClaw
