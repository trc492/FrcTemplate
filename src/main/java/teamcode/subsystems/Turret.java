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
import frclib.sensor.FrcEncoder.EncoderType;
import teamcode.RobotParams;
import trclib.command.CmdMechanismCharacterization;
import trclib.controller.TrcMotorModel;
import trclib.controller.TrcTrapezoidProfile;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements a Turret Subsystem: a motor turns the turret, and its built-in encoder (zero calibrated
 * against the lower limit switch, or by stalling against the lower hard stop) or an absolute encoder measures the
 * turret angle. A turret should have hard stops so it can't be spun round and round, twisting the wiring harness
 * (even with the robot off); the soft limits keep it off them.
 * <p>
 * Turret angle: degrees in the robot frame, 0 = facing the robot's front, counter-clockwise positive (seen from
 * above): left is 90, right is -90. Set MOTOR_INVERTED (and ABS_ENCODER_INVERTED) so positive power turns it
 * counter-clockwise and the angle increases.
 * </p>
 * <p>
 * Options (switches in Params): a second motor (follower), lower and upper limit switches, an absolute encoder (e.g.
 * for a CR servo, which has no encoder of its own). Turn on the ones the robot has and delete the code of the ones it
 * never will; a switch that stays can turn a feature off while its hardware isn't built yet or while debugging, and
 * the turret still works without it.
 * </p>
 * <p>
 * Tuning (FrcTest Tune Subsystem): the tune item MOTOR_NAME tunes the turret's position PID and feedforward.
 * AltFunc+Start loads the configured values to the Dashboard, Start button turns the turret to the Dashboard target
 * with the Dashboard values, DpadUp/DpadDown step through the presets, Back button stops it. The tune item
 * MOTOR_NAME + ".Characterize" characterizes the turret (CmdMechanismCharacterization, Position): Start button runs it
 * over the turret's travel, any button stops it. A usable result is loaded into the MOTOR_NAME tune item, so Start
 * button on that item tries it; copy the values into Params once they work.
 * </p>
 */
public class Turret extends TrcSubsystem<Turret.ButtonAction, Turret.AnalogAction>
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
        // Input: turret power, positive turns it counter-clockwise (left). Uses PID control: it stops at the ends of
        // the travel and holds the turret.
        Move,
        // Same as Move without PID control. It works without a valid turret angle.
        ManualMove
    }   //enum AnalogAction

    public static final String SUBSYSTEM_NAME = "Turret";
    // An absolute encoder knows the turret angle at power up: no zero calibration needed.
    private static final boolean NEED_ZERO_CAL =
        !Params.HAS_ABSOLUTE_ENCODER && !Params.HAS_MOTOR_ABSOLUTE_ENCODER;

    public static final class Params
    {
        // Second motor driving the turret together with the first (it follows the first).
        private static final boolean HAS_TWO_MOTORS             = false;
        // Limit switch at the lower end of the travel: zero calibration stops on it instead of on a motor stall.
        private static final boolean HAS_LOWER_LIMIT_SWITCH     = true;
        // Limit switch at the upper end of the travel: the turret stops there.
        private static final boolean HAS_UPPER_LIMIT_SWITCH     = false;
        // Absolute encoder on the turret, either one of these: one on the CAN bus or an analog input (e.g. a
        // CANcoder), or one wired to the data port of a SPARK MAX (e.g. a REV Through Bore). It measures the turret
        // angle instead of the motor encoder, and knows it at power up (no zero calibration). Required with a CR servo.
        private static final boolean HAS_ABSOLUTE_ENCODER       = false;
        public static final boolean HAS_MOTOR_ABSOLUTE_ENCODER  = false;

        // CanTalonFx, CanSparkMax etc. HAS_MOTOR_ABSOLUTE_ENCODER needs CanSparkMax. CRServo needs
        // HAS_ABSOLUTE_ENCODER, and its motor ID is the PWM channel.
        public static final MotorType MOTOR_TYPE                = MotorType.CanTalonFx;
        // CanSparkMax only: true for a brushless motor (e.g. NEO).
        public static final SparkMaxMotorParams SPARKMAX_PARAMS = new SparkMaxMotorParams(true);
        // A CR servo runs from its own regulated supply: no voltage compensation, and its gains are in power units.
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = MOTOR_TYPE != MotorType.CRServo;
        public static final boolean MOTOR_BRAKE_ENABLED         = true;

        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".motor";
        public static final int MOTOR_ID                        = RobotParams.HwConfig.CANID_TURRET_MOTOR;
        public static final boolean MOTOR_INVERTED              = false;

        // HAS_TWO_MOTORS only.
        public static final String FOLLOWER_MOTOR_NAME          = SUBSYSTEM_NAME + ".follower";
        public static final int FOLLOWER_MOTOR_ID               = RobotParams.HwConfig.CANID_TURRET_FOLLOWER;
        public static final boolean FOLLOWER_MOTOR_INVERTED     = false;

        // HAS_LOWER_LIMIT_SWITCH only.
        public static final String LOWER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".lowerLimit";
        public static final int LOWER_LIMIT_SWITCH_CHANNEL      = RobotParams.HwConfig.DIO_TURRET_LOWER_LIMIT;
        public static final boolean LOWER_LIMIT_SWITCH_INVERTED = false;

        // HAS_UPPER_LIMIT_SWITCH only.
        public static final String UPPER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".upperLimit";
        public static final int UPPER_LIMIT_SWITCH_CHANNEL      = RobotParams.HwConfig.DIO_TURRET_UPPER_LIMIT;
        public static final boolean UPPER_LIMIT_SWITCH_INVERTED = false;

        // HAS_ABSOLUTE_ENCODER only. CANCoder or Canandmag (the ID is the CAN ID), or AnalogEncoder (the ID is the
        // analog channel).
        public static final String ABS_ENCODER_NAME             = SUBSYSTEM_NAME + ".absEncoder";
        public static final EncoderType ABS_ENCODER_TYPE        = EncoderType.CANCoder;
        public static final int ABS_ENCODER_ID                  = RobotParams.HwConfig.CANID_TURRET_ENCODER;
        // HAS_ABSOLUTE_ENCODER and HAS_MOTOR_ABSOLUTE_ENCODER: the encoder reads one turn as 0 to 1.
        // ABS_ENC_ZERO_OFFSET is the reading with the turret at ABS_ENC_ZERO_POS degrees.
        // HAS_ABSOLUTE_ENCODER: mount the encoder so that the turret doesn't go through the point where the reading
        // jumps from 1 to 0, i.e. so that it reads about 0.5 in the middle of the travel.
        // HAS_MOTOR_ABSOLUTE_ENCODER: the SPARK MAX moves the jump to the zero offset, so ABS_ENC_ZERO_POS must be
        // outside of the travel, in the gap between the hard stops.
        public static final boolean ABS_ENCODER_INVERTED        = false;
        public static final double ABS_ENC_ZERO_OFFSET          = HAS_MOTOR_ABSOLUTE_ENCODER? 0.0: 0.5;
        public static final double ABS_ENC_ZERO_POS             = HAS_MOTOR_ABSOLUTE_ENCODER? -180.0: 0.0;
        public static final double ABS_ENC_DEG_PER_ROTATION     = 360.0;
        // AnalogEncoder only: a reading below this means that the encoder has no power. The encoder in an Axon servo
        // gets its power from the servo.
        public static final double ABS_ENC_MIN_VALID_READING    = 0.002;

        // Motor encoder (no absolute encoder).
        public static final double GEAR_RATIO                   = 40.0;     // motor turns per turret turn
        public static final double DEG_PER_ROTATION             = 360.0/GEAR_RATIO;
        // Travel: from the lower end (lower limit switch or hard stop, behind on the right) counter-clockwise to the
        // upper end (behind on the left); the hard stops sit in the gap behind the robot.
        // All the position values need to be determined for the subsystem and update posPresets accordingly.
        public static final double POS_OFFSET                   = -162.5;
        public static final double MIN_POS                      = POS_OFFSET;
        public static final double MAX_POS                      = 162.5;
        public static final double RIGHT_POS                    = -90.0;
        public static final double FRONT_POS                    = 0.0;
        public static final double LEFT_POS                     = 90.0;
        public static final double TURTLE_POS                   = FRONT_POS;
        public static final double TURTLE_DELAY                 = 0.0;
        public static final double POS_PRESET_TOLERANCE         = 5.0;
        public static final double[] posPresets                 = {MIN_POS, RIGHT_POS, FRONT_POS, LEFT_POS, MAX_POS};

        public static final double POS_PID_TOLERANCE            = 1.0;
        // The PID control of the motor controller can't use HAS_ABSOLUTE_ENCODER or USE_MOTION_PROFILE.
        public static final boolean USE_SOFTWARE_PID            = true;
        // Position PID and feedforward kS/kV/kA in volts (in power units for a CR servo), from tuning or
        // characterization.
        public static final TrcMotor.PidParams posPidParams = new TrcMotor.PidParams()
            .setPidCoefficients(0.3, 0.0, 0.0065, 0.0, 0.0)
            .setFFCoefficients(0.22, 0.013, 0.0001)
            .setVoltageGainEnabled(MOTOR_TYPE != MotorType.CRServo)
            .setPidControlParams(POS_PID_TOLERANCE, USE_SOFTWARE_PID);

        // Motion profile for position moves (USE_MOTION_PROFILE; off: plain PID with the power limit): maximum velocity
        // (deg/s), acceleration and deceleration (deg/s^2), in the positive direction, then in the negative one (NEG_).
        // Characterization measures them (with headroom for the PID).
        private static final boolean USE_MOTION_PROFILE         = false;
        public static final double PROFILE_MAX_VEL              = 180.0;
        public static final double PROFILE_MAX_ACCEL            = 360.0;
        public static final double PROFILE_MAX_DECEL            = 360.0;
        public static final double PROFILE_NEG_MAX_VEL          = 180.0;
        public static final double PROFILE_NEG_MAX_ACCEL        = 360.0;
        public static final double PROFILE_NEG_MAX_DECEL        = 360.0;

        // Applies with and without PID control: full power of a strong motor can damage the mechanism.
        public static final double POWER_LIMIT                  = 0.5;
        public static final double ZERO_CAL_POWER               = -0.1;
        public static final double ZERO_CAL_TIMEOUT             = 0.0;

        // Zero calibration by stalling (no lower limit switch, no absolute encoder) needs stall protection.
        public static final double STALL_MIN_POWER              = Math.abs(ZERO_CAL_POWER);
        public static final double STALL_TOLERANCE              = 0.1;
        public static final double STALL_TIMEOUT                = 0.2;
        public static final double STALL_RESET_TIMEOUT          = 0.0;
    }   //class Params

    // The turret's characterization parameters (power model for a CR servo, whose power is not a voltage).
    private static final CmdMechanismCharacterization.Params charParams =
        CmdMechanismCharacterization.Params.forPosition(Params.MIN_POS, Params.MAX_POS)
            .setPowerModel(Params.MOTOR_TYPE == MotorType.CRServo)
            .setMaxPower(Params.POWER_LIMIT);

    private final TrcMotor motor;
    // False until an analog absolute encoder gives a valid reading.
    private boolean positionValid =
        !Params.HAS_ABSOLUTE_ENCODER || Params.ABS_ENCODER_TYPE != EncoderType.AnalogEncoder;
    // Last power sent by each analog action.
    private double prevMovePower = 0.0;
    private double prevManualPower = 0.0;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    private final TrcDataLog.DoubleEntry powerEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/power", null);
    private final TrcDataLog.DoubleEntry currentEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/current", "A");
    private final TrcDataLog.DoubleEntry posEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pos", "deg");
    private final TrcDataLog.DoubleEntry targetEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/target", "deg");

    /**
     * Constructor: Creates an instance of the object.
     */
    public Turret()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL, ButtonAction.class, AnalogAction.class);

        FrcMotorActuator.Params motorParams = new FrcMotorActuator.Params()
            .setPrimaryMotor(
                Params.MOTOR_NAME, Params.MOTOR_TYPE, Params.MOTOR_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED, Params.MOTOR_ID, null,
                Params.SPARKMAX_PARAMS)
            .setPositionPresets(Params.POS_PRESET_TOLERANCE, Params.posPresets);

        if (Params.HAS_ABSOLUTE_ENCODER)
        {
            // The absolute encoder measures the turret angle: its reading (0 to 1) is scaled to degrees.
            motorParams
                .setExternalEncoder(
                    Params.ABS_ENCODER_NAME, Params.ABS_ENCODER_TYPE, Params.ABS_ENCODER_INVERTED,
                    Params.ABS_ENCODER_ID, null, false)
                .setPositionScaleAndOffset(
                    Params.ABS_ENC_DEG_PER_ROTATION, Params.ABS_ENC_ZERO_POS, Params.ABS_ENC_ZERO_OFFSET);
        }
        else if (Params.HAS_MOTOR_ABSOLUTE_ENCODER)
        {
            // Same, but the motor controller reads the encoder and applies the zero offset.
            motorParams
                .setMotorAbsoluteEncoder(Params.ABS_ENCODER_INVERTED, Params.ABS_ENC_ZERO_OFFSET)
                .setPositionScaleAndOffset(Params.ABS_ENC_DEG_PER_ROTATION, Params.ABS_ENC_ZERO_POS);
        }
        else
        {
            // The motor encoder measures the turret angle, from the lower end found by zero calibration (POS_OFFSET).
            motorParams.setPositionScaleAndOffset(Params.DEG_PER_ROTATION, Params.POS_OFFSET);
        }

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

        if (Params.HAS_LOWER_LIMIT_SWITCH)
        {
            // Let the limit switch stop the motor, not only the zero calibration.
            motor.enableLowerLimitSwitch(Params.LOWER_LIMIT_SWITCH_INVERTED);
        }
        else if (NEED_ZERO_CAL)
        {
            // Zero calibration stalls the turret against its lower hard stop: stall protection detects that (and
            // protects the motor).
            motor.setStallProtection(
                Params.STALL_MIN_POWER, Params.STALL_TOLERANCE, Params.STALL_TIMEOUT, Params.STALL_RESET_TIMEOUT);
        }

        if (Params.HAS_UPPER_LIMIT_SWITCH)
        {
            motor.enableUpperLimitSwitch(Params.UPPER_LIMIT_SWITCH_INVERTED);
        }
        // Soft limits keep the turret off its hard stops, with or without limit switches.
        motor.setSoftPositionLimits(Params.MIN_POS, Params.MAX_POS, false);
        addCharacterization(Params.MOTOR_NAME, motor, charParams);
    }   //Turret

    /**
     * This method returns the created motor.
     *
     * @return created motor.
     */
    public TrcMotor getMotor()
    {
        return motor;
    }   //getMotor

    /**
     * This method checks if position control is allowed: always, except with an analog absolute encoder that has not
     * given a valid reading since the robot was turned on. It logs a warning if not.
     *
     * @param operation specifies the refused operation, for the warning.
     * @return true if position control is allowed, false otherwise.
     */
    private boolean checkPositionValid(String operation)
    {
        if (!positionValid)
        {
            positionValid = motor.getEncoderRawPosition() >= Params.ABS_ENC_MIN_VALID_READING;
            if (!positionValid)
            {
                motor.tracer.traceWarn(
                    instanceName, "%s refused: no reading from the absolute encoder (no power or unplugged?).",
                    operation);
            }
        }

        return positionValid;
    }   //checkPositionValid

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
     * This method starts zero calibrate of the subsystem (not with an absolute encoder: NEED_ZERO_CAL is off then).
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
        if (checkPositionValid("resetState"))
        {
            motor.setPosition(Params.TURTLE_DELAY, Params.TURTLE_POS, true, Params.POWER_LIMIT);
        }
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
        if (checkPositionValid("subsystemAction " + action))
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
                    if (checkPositionValid("subsystemControl"))
                    {
                        motor.setPidPower(power, Params.POWER_LIMIT, Params.MIN_POS, Params.MAX_POS, true);
                    }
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
        if (tuneItemName.equalsIgnoreCase(Params.MOTOR_NAME) &&
            (action == TuneAction.Stop || checkPositionValid("tuneSubsystem " + action)))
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
     * This method appends the turret state to its data log entries.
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
     * it. The target is where the turret is, so it doesn't move before the target is changed.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.MOTOR_NAME))
        {
            putTuneParams(Params.posPidParams, motor.getPosition(), motor::getPosition, motor::getPidTarget);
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
        if (tuneItemName.equalsIgnoreCase(Params.MOTOR_NAME))
        {
            TrcMotor.PidParams pidParams = getTuneParams();

            motor.setPositionPidParameters(pidParams, null);
            applyTuneProfile(motor);
            motor.tracer.traceInfo(instanceName, "Tune %s: pidParams=%s", tuneItemName, pidParams);
        }
    }   //updateParamsFromDashboard

}   //class Turret
