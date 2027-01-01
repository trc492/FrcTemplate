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

import frclib.motor.FrcCANSparkMax.SparkMaxMotorParams;
import frclib.motor.FrcMotorActuator;
import frclib.motor.FrcMotorActuator.MotorType;
import teamcode.RobotParams;
import trclib.command.CmdMechanismCharacterization;
import trclib.controller.TrcMotorModel;
import trclib.controller.TrcPidController;
import trclib.controller.TrcTrapezoidProfile;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements an Elevator Subsystem: one or two motors raise the elevator, with the built-in encoder
 * measuring its height. Without a lower limit switch, it zero calibrates the built-in relative encoder by stalling
 * the elevator against its lower end. It holds the elevator against gravity by adding a gravity compensation, kG, the
 * same at every height.
 * <p>
 * Options (switches in Params): a second motor (follower), lower and upper limit switches. Turn on the ones the robot
 * has and delete the code of the ones it never will; a switch that stays can turn a feature off while its hardware
 * isn't built yet or while debugging, and the elevator still works without it.
 * </p>
 * <p>
 * Tuning (FrcTest Tune Subsystem): the tune item PRIMARY_MOTOR_NAME tunes the elevator's position PID, feedforward
 * and gravity compensation. AltFunc+Start loads the configured values to the Dashboard, Start button moves the
 * elevator to the Dashboard target with the Dashboard values, DpadUp/DpadDown step through the presets, Back button
 * stops it. The tune item PRIMARY_MOTOR_NAME + ".Characterize" characterizes the elevator
 * (CmdMechanismCharacterization, Elevator): Start button runs it over the elevator's travel, any button stops it. A
 * usable result is loaded into the PRIMARY_MOTOR_NAME tune item, so Start button on that item tries it; copy the
 * values into Params once they work.
 * </p>
 */
public class Elevator extends TrcSubsystem<Elevator.ButtonAction, Elevator.AnalogAction>
{
    /**
     * This enum specifies what a gamepad button can do with this subsystem.
     */
    public enum ButtonAction
    {
        PresetPosUp,
        PresetPosDown
    }   //enum ButtonAction

    /**
     * This enum specifies what the analog controls of a gamepad can do with this subsystem.
     */
    public enum AnalogAction
    {
        // Input: elevator power, positive raises it. Uses PID control: it stops at the ends of the travel and holds
        // the elevator.
        Move,
        // Same as Move without PID control and gravity compensation.
        ManualMove
    }   //enum AnalogAction

    public static final String SUBSYSTEM_NAME = "Elevator";
    private static final boolean NEED_ZERO_CAL = true;

    public static final class Params
    {
        // Second motor driving the elevator together with the first (it follows the first).
        private static final boolean HAS_TWO_MOTORS             = false;
        // Limit switch at the lower end of the elevator: zero calibration stops on it instead of on a motor stall.
        private static final boolean HAS_LOWER_LIMIT_SWITCH     = false;
        // Limit switch at the upper end of the elevator: the elevator stops there.
        private static final boolean HAS_UPPER_LIMIT_SWITCH     = false;

        // CanTalonFx, CanSparkMax etc.
        public static final MotorType MOTOR_TYPE                = MotorType.CanTalonFx;
        // CanSparkMax only: true for a brushless motor (e.g. NEO).
        public static final SparkMaxMotorParams SPARKMAX_PARAMS = new SparkMaxMotorParams(true);
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_ENABLED         = true;

        public static final String PRIMARY_MOTOR_NAME           = SUBSYSTEM_NAME + ".primary";
        public static final int PRIMARY_MOTOR_ID                = RobotParams.HwConfig.CANID_ELEVATOR_PRIMARY;
        public static final boolean PRIMARY_MOTOR_INVERTED      = false;

        // HAS_TWO_MOTORS only.
        public static final String FOLLOWER_MOTOR_NAME          = SUBSYSTEM_NAME + ".follower";
        public static final int FOLLOWER_MOTOR_ID               = RobotParams.HwConfig.CANID_ELEVATOR_FOLLOWER;
        public static final boolean FOLLOWER_MOTOR_INVERTED     = false;

        // HAS_LOWER_LIMIT_SWITCH only.
        public static final String LOWER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".lowerLimit";
        public static final int LOWER_LIMIT_SWITCH_CHANNEL      = RobotParams.HwConfig.DIO_ELEVATOR_LOWER_LIMIT;
        public static final boolean LOWER_LIMIT_SWITCH_INVERTED = false;

        // HAS_UPPER_LIMIT_SWITCH only.
        public static final String UPPER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".upperLimit";
        public static final int UPPER_LIMIT_SWITCH_CHANNEL      = RobotParams.HwConfig.DIO_ELEVATOR_UPPER_LIMIT;
        public static final boolean UPPER_LIMIT_SWITCH_INVERTED = false;

        // Elevator height in inches from the floor; the lower end is at POS_OFFSET.
        // All the position values need to be determined for the subsystem and update posPresets accordingly.
        public static final double GEAR_RATIO                   = 10.0;     // motor turns per drum turn
        public static final double DRUM_RADIUS                  = 1.0;      // in inches
        public static final double INCHES_PER_ROTATION          = 2.0*Math.PI*DRUM_RADIUS/GEAR_RATIO;
        public static final double POS_OFFSET                   = 10.0;
        public static final double MIN_POS                      = POS_OFFSET;
        public static final double MAX_POS                      = 40.0;
        public static final double TURTLE_POS                   = MIN_POS;
        public static final double TURTLE_DELAY                 = 0.0;
        public static final double POS_PRESET_TOLERANCE         = 1.0;
        public static final double[] posPresets                 = {MIN_POS, 15.0, 20.0, 25.0, 30.0, 35.0, MAX_POS};

        public static final double POS_PID_TOLERANCE            = 0.5;
        // The PID control of the motor controller can't use USE_MOTION_PROFILE.
        public static final boolean USE_SOFTWARE_PID            = true;
        // Position PID and feedforward kS/kV/kA in volts, from tuning or characterization.
        public static final TrcMotor.PidParams posPidParams = new TrcMotor.PidParams()
            .setPidCoefficients(5.0, 0.0, 0.075, 0.0, 0.0)
            .setFFCoefficients(0.2, 0.19, 0.002)
            .setVoltageGainEnabled(true)
            .setPidControlParams(POS_PID_TOLERANCE, USE_SOFTWARE_PID);

        // Motion profile for position moves (USE_MOTION_PROFILE; off: plain PID with the power limit): maximum velocity
        // (in/s), acceleration and deceleration (in/s^2), in the positive direction, then in the negative one (NEG_).
        // Down (negative) can be faster: gravity helps. Characterization measures them (with headroom for the PID).
        private static final boolean USE_MOTION_PROFILE         = false;
        public static final double PROFILE_MAX_VEL              = 20.0;
        public static final double PROFILE_MAX_ACCEL            = 40.0;
        public static final double PROFILE_MAX_DECEL            = 40.0;
        public static final double PROFILE_NEG_MAX_VEL          = 30.0;
        public static final double PROFILE_NEG_MAX_ACCEL        = 40.0;
        public static final double PROFILE_NEG_MAX_DECEL        = 60.0;

        // Applies with and without PID control: full power of a strong motor can damage the mechanism.
        public static final double POWER_LIMIT                  = 0.5;
        // Gravity compensation: GRAVITY_KG holds the elevator at any height. Same units as the feedforward: volts
        // with voltage gain enabled in posPidParams, power otherwise. The PID control of a SPARK MAX can't add it.
        // Characterization measures it.
        public static final double GRAVITY_KG                   = 0.21;
        public static final double ZERO_CAL_POWER               = -0.1;
        public static final double ZERO_CAL_TIMEOUT             = 0.0;

        // Zero calibration by stalling (no lower limit switch) needs stall protection.
        public static final double STALL_MIN_POWER              = Math.abs(ZERO_CAL_POWER);
        public static final double STALL_TOLERANCE              = 0.05;
        public static final double STALL_TIMEOUT                = 0.2;
        public static final double STALL_RESET_TIMEOUT          = 0.0;
    }   //class Params

    // The elevator's characterization parameters.
    private static final CmdMechanismCharacterization.Params charParams =
        CmdMechanismCharacterization.Params.forElevator(Params.MIN_POS, Params.MAX_POS)
            .setMaxPower(Params.POWER_LIMIT);

    private final TrcMotor motor;
    // Gravity compensation kG from the Dashboard while tuning, null to use the configured one.
    private Double tuneGravityKg = null;
    // Last power sent by each analog action.
    private double prevMovePower = 0.0;
    private double prevManualPower = 0.0;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    private final TrcDataLog.DoubleEntry powerEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/power", null);
    private final TrcDataLog.DoubleEntry currentEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/current", "A");
    private final TrcDataLog.DoubleEntry posEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pos", "in");
    private final TrcDataLog.DoubleEntry targetEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/target", "in");

    /**
     * Constructor: Creates an instance of the object.
     */
    public Elevator()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL, ButtonAction.class, AnalogAction.class);

        FrcMotorActuator.Params motorParams = new FrcMotorActuator.Params()
            .setPrimaryMotor(
                Params.PRIMARY_MOTOR_NAME, Params.MOTOR_TYPE, Params.PRIMARY_MOTOR_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED, Params.PRIMARY_MOTOR_ID, null,
                Params.SPARKMAX_PARAMS)
            // The motor encoder measures the height, from the lower end found by zero calibration (POS_OFFSET).
            .setPositionScaleAndOffset(Params.INCHES_PER_ROTATION, Params.POS_OFFSET)
            .setPositionPresets(Params.POS_PRESET_TOLERANCE, Params.posPresets);

        if (Params.HAS_TWO_MOTORS)
        {
            motorParams.addFollowerMotor(
                Params.FOLLOWER_MOTOR_NAME, Params.MOTOR_TYPE, Params.FOLLOWER_MOTOR_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED, Params.FOLLOWER_MOTOR_ID, null,
                Params.SPARKMAX_PARAMS);
        }

        if (Params.HAS_LOWER_LIMIT_SWITCH)
        {
            motorParams.setLowerLimitSwitch(
                Params.LOWER_LIMIT_SWITCH_NAME, Params.LOWER_LIMIT_SWITCH_CHANNEL, Params.LOWER_LIMIT_SWITCH_INVERTED);
        }

        if (Params.HAS_UPPER_LIMIT_SWITCH)
        {
            motorParams.setUpperLimitSwitch(
                Params.UPPER_LIMIT_SWITCH_NAME, Params.UPPER_LIMIT_SWITCH_CHANNEL, Params.UPPER_LIMIT_SWITCH_INVERTED);
        }

        motor = new FrcMotorActuator(motorParams).getMotor();
        motor.setPositionPidParameters(Params.posPidParams, null);
        if (Params.USE_MOTION_PROFILE)
        {
            motor.enableMotionProfile(
                new TrcTrapezoidProfile(
                    Params.PROFILE_MAX_VEL, Params.PROFILE_MAX_ACCEL, Params.PROFILE_MAX_DECEL)
                    .setNegativeDirectionLimits(
                        Params.PROFILE_NEG_MAX_VEL, Params.PROFILE_NEG_MAX_ACCEL, Params.PROFILE_NEG_MAX_DECEL));
        }
        motor.setPositionPidPowerComp(this::getGravityComp);

        if (Params.HAS_LOWER_LIMIT_SWITCH)
        {
            // Let the limit switch stop the motor, not only the zero calibration.
            motor.enableLowerLimitSwitch(Params.LOWER_LIMIT_SWITCH_INVERTED);
        }
        else
        {
            // Zero calibration stalls the elevator against its lower end: stall protection detects that (and protects
            // the motor).
            motor.setStallProtection(
                Params.STALL_MIN_POWER, Params.STALL_TOLERANCE, Params.STALL_TIMEOUT, Params.STALL_RESET_TIMEOUT);
        }

        if (Params.HAS_UPPER_LIMIT_SWITCH)
        {
            motor.enableUpperLimitSwitch(Params.UPPER_LIMIT_SWITCH_INVERTED);
        }
        // Soft limits protect the elevator, with or without limit switches.
        motor.setSoftPositionLimits(Params.MIN_POS, Params.MAX_POS, false);
        addCharacterization(Params.PRIMARY_MOTOR_NAME, motor, charParams);
    }   //Elevator

    /**
     * This method returns the created elevator motor.
     *
     * @return created elevator motor.
     */
    public TrcMotor getMotor()
    {
        return motor;
    }   //getMotor

    /**
     * This method calculates the power required to make the elevator gravity neutral: kG, converted from volts to
     * power when the position PID uses voltage gain.
     *
     * @param motor specifies the motor for determining its gravity comp power.
     * @param currPower specifies the current applied PID power (not used).
     * @return calculated compensation power.
     */
    private double getGravityComp(TrcMotor motor, double currPower)
    {
        double gravityComp = tuneGravityKg != null? tuneGravityKg: Params.GRAVITY_KG;
        TrcMotor.PidParams pidParams = motor.getPositionPidParameters();

        if (pidParams.useSoftwarePid && pidParams.voltageGainEnabled)
        {
            // kG is in volts: divide by the battery voltage (nominal if the platform doesn't provide it).
            Double batteryVoltage = TrcRobot.getBatteryVoltage();
            gravityComp /= batteryVoltage != null && batteryVoltage > 1.0?
                batteryVoltage: TrcPidController.DEF_NOMINAL_VOLTAGE;
        }

        return gravityComp;
    }   //getGravityComp

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        motor.cancel();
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
        motor.zeroCalibrate(owner, Params.ZERO_CAL_POWER, completionEvent, Params.ZERO_CAL_TIMEOUT);
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        motor.setPosition(Params.TURTLE_DELAY, Params.TURTLE_POS, true, Params.POWER_LIMIT);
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
            case PresetPosUp:
                motor.presetPositionUp(null, Params.POWER_LIMIT);
                break;

            case PresetPosDown:
                motor.presetPositionDown(null, Params.POWER_LIMIT);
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
    public void subsystemControl(AnalogAction action, double... inputs)
    {
        // The power limit protects the mechanism from a strong motor, with and without PID control.
        double power = inputs[0]*Params.POWER_LIMIT;

        // Only when the stick has moved, so a stick at rest doesn't stop a preset or an auto task.
        switch (action)
        {
            case Move:
                if (power != prevMovePower)
                {
                    motor.setPidPower(power, Params.POWER_LIMIT, Params.MIN_POS, Params.MAX_POS, true);
                    prevMovePower = power;
                }
                break;

            case ManualMove:
                if (power != prevManualPower)
                {
                    motor.setPower(power);
                    prevManualPower = power;
                }
                break;
        }
    }   //subsystemControl

    /**
     * This method is called to move the tune item if the subsystem owns it: to the tune target or to the next preset.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.PRIMARY_MOTOR_NAME))
        {
            tunePositionMotor(action, motor, Params.MIN_POS, Params.MAX_POS, Params.POWER_LIMIT);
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
     * This method appends the elevator state to its data log entries.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        powerEntry.append(motor.getPower());
        posEntry.append(motor.getPosition());
        targetEntry.append(motor.getPidTarget());
        if (slowLoop)
        {
            currentEntry.append(motor.getCurrent());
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
                lineNum, "%s: power=%.3f, current=%.3f, pos=%.3f/%.3f",
                SUBSYSTEM_NAME, powerEntry.getLastValue(), currentEntry.getLastValue(), posEntry.getLastValue(),
                targetEntry.getLastValue());
        }

        return lineNum + 1;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard if the subsystem owns
     * it. The target is where the elevator is, so it doesn't move before the target is changed.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.PRIMARY_MOTOR_NAME))
        {
            putTuneParams(Params.posPidParams, motor.getPosition(), motor::getPosition, motor::getPidTarget);
            dashboard.putNumber(DBKEY_TUNE_GRAVITY, Params.GRAVITY_KG);
            if (Params.USE_MOTION_PROFILE)
            {
                putTuneProfile(
                    new TrcMotorModel.ProfileLimits(
                        Params.PROFILE_MAX_VEL, Params.PROFILE_MAX_ACCEL, Params.PROFILE_MAX_DECEL,
                        Params.PROFILE_NEG_MAX_VEL, Params.PROFILE_NEG_MAX_ACCEL, Params.PROFILE_NEG_MAX_DECEL));
            }
        }
    }   //updateParamsToDashboard

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item if the subsystem owns it. It
     * doesn't move the item (see tuneSubsystem).
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.PRIMARY_MOTOR_NAME))
        {
            TrcMotor.PidParams pidParams = getTuneParams();

            motor.setPositionPidParameters(pidParams, null);
            applyTuneProfile(motor);
            tuneGravityKg = getTuneGravity();
            motor.tracer.traceInfo(
                instanceName, "Tune %s: pidParams=%s, gravityKg=%.3f", tuneItemName, pidParams, tuneGravityKg);
        }
    }   //updateParamsFromDashboard

}   //class Elevator
