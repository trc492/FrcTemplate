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
 * This class implements a CrServoArm Subsystem: one or two servos running in Continuous Rotation mode (e.g. Axon)
 * turn the arm, and an absolute encoder (e.g. the Axon's built-in one, or one on the arm axle) measures the arm angle.
 * The absolute encoder knows the angle at power up, so there is no zero calibration and the limit switches are only
 * for range protection. It holds the arm against gravity by adding a gravity compensation that depends on the arm
 * angle: kG times cos(angle from horizontal).
 * <p>
 * The encoder of an Axon servo reads 0 V without servo power. Until there is a valid reading, the arm refuses position
 * control (a wrong angle would drive it into its ends); ManualMove still works.
 * </p>
 * <p>
 * Options (switches in Params): a second servo (follower), lower and upper limit switches. Turn on the ones the robot
 * has and delete the code of the ones it never will; a switch that stays can turn a feature off while its hardware
 * isn't built yet or while debugging, and the arm still works without it.
 * </p>
 * <p>
 * Tuning (FrcTest Tune Subsystem): the tune item PRIMARY_MOTOR_NAME tunes the arm's position PID, feedforward and
 * gravity compensation. AltFunc+Start loads the configured values to the Dashboard, Start button moves the arm to the
 * Dashboard target with the Dashboard values, DpadUp/DpadDown step through the presets, Back button stops it. The
 * tune item PRIMARY_MOTOR_NAME + ".Characterize" characterizes the arm (CmdMechanismCharacterization, Arm, power
 * model since a CR servo's power is not a voltage): Start button runs it over the arm's travel, any button stops it. A
 * usable result is loaded into the PRIMARY_MOTOR_NAME tune item (in power units), so Start button on that item tries
 * it; copy the values into Params once they work.
 * </p>
 */
public class CrServoArm extends TrcSubsystem<CrServoArm.ButtonAction, CrServoArm.AnalogAction>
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
        // Input: arm power, positive raises it. Uses PID control: it stops at the ends of the travel and holds the arm.
        Move,
        // Same as Move without PID control and gravity compensation. It works without a valid arm angle.
        ManualMove
    }   //enum AnalogAction

    public static final String SUBSYSTEM_NAME = "CrServoArm";
    private static final boolean NEED_ZERO_CAL = false;

    public static final class Params
    {
        // Second servo driving the arm together with the first (it follows the first).
        private static final boolean HAS_TWO_MOTORS             = true;
        // Limit switch at the lower end of the arm: the arm stops there.
        private static final boolean HAS_LOWER_LIMIT_SWITCH     = false;
        // Limit switch at the upper end of the arm: the arm stops there.
        private static final boolean HAS_UPPER_LIMIT_SWITCH     = false;

        public static final MotorType MOTOR_TYPE                = MotorType.CRServo;
        // A servo runs from its own regulated supply: no voltage compensation; brake mode doesn't apply.
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = false;
        public static final boolean MOTOR_BRAKE_ENABLED         = false;

        public static final String PRIMARY_MOTOR_NAME           = SUBSYSTEM_NAME + ".primary";
        public static final int PRIMARY_MOTOR_CHANNEL           = RobotParams.HwConfig.PWM_CRSERVOARM_PRIMARY;
        public static final boolean PRIMARY_MOTOR_INVERTED      = false;

        // HAS_TWO_MOTORS only.
        public static final String FOLLOWER_MOTOR_NAME          = SUBSYSTEM_NAME + ".follower";
        public static final int FOLLOWER_MOTOR_CHANNEL          = RobotParams.HwConfig.PWM_CRSERVOARM_FOLLOWER;
        public static final boolean FOLLOWER_MOTOR_INVERTED     = true;

        // HAS_LOWER_LIMIT_SWITCH only.
        public static final String LOWER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".lowerLimit";
        public static final int LOWER_LIMIT_SWITCH_CHANNEL      = RobotParams.HwConfig.DIO_CRSERVOARM_LOWER_LIMIT;
        public static final boolean LOWER_LIMIT_SWITCH_INVERTED = false;

        // HAS_UPPER_LIMIT_SWITCH only.
        public static final String UPPER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".upperLimit";
        public static final int UPPER_LIMIT_SWITCH_CHANNEL      = RobotParams.HwConfig.DIO_CRSERVOARM_UPPER_LIMIT;
        public static final boolean UPPER_LIMIT_SWITCH_INVERTED = false;

        // Absolute encoder: AnalogEncoder (the ID is the analog channel), CANCoder or Canandmag (the ID is the CAN ID).
        public static final String ABS_ENCODER_NAME             = SUBSYSTEM_NAME + ".absEncoder";
        public static final EncoderType ABS_ENCODER_TYPE        = EncoderType.AnalogEncoder;
        public static final int ABS_ENCODER_ID                  = RobotParams.HwConfig.AIN_CRSERVOARM_ENCODER;
        // The encoder reads one turn as 0 to 1. ABS_ENC_ZERO_OFFSET is the reading with the arm at ABS_ENC_ZERO_POS
        // degrees. Mount the encoder so that the arm doesn't go through the point where the reading jumps from 1 to 0.
        public static final boolean ABS_ENCODER_INVERTED        = false;
        public static final double ABS_ENC_ZERO_OFFSET          = 0.5;
        public static final double ABS_ENC_ZERO_POS             = 0.0;
        public static final double ABS_ENC_DEG_PER_ROTATION     = 360.0;
        // AnalogEncoder only: a reading below this means that the encoder has no power.
        public static final double ABS_ENC_MIN_VALID_READING    = 0.002;

        // Arm angle in degrees, 0 = horizontal, 90 = straight up, -90 = straight down.
        // All the position values need to be determined for the subsystem and update posPresets accordingly.
        public static final double MIN_POS                      = -50.0;
        public static final double MAX_POS                      = 120.0;
        public static final double TURTLE_POS                   = MIN_POS;
        public static final double TURTLE_DELAY                 = 0.0;
        public static final double POS_PRESET_TOLERANCE         = 10.0;
        public static final double[] posPresets                 = {MIN_POS, -30.0, 0.0, 30.0, 60.0, 90.0, MAX_POS};

        public static final double POS_PID_TOLERANCE            = 1.0;
        public static final boolean USE_SOFTWARE_PID            = true;
        // Position PID and feedforward kS/kV/kA in power units (no voltage gain: a CR servo's power is not a voltage),
        // from tuning or characterization.
        public static final TrcMotor.PidParams posPidParams = new TrcMotor.PidParams()
            .setPidCoefficients(0.2, 0.0, 0.003, 0.0, 0.0)
            .setFFCoefficients(0.017, 0.0026, 0.0001)
            .setPidControlParams(POS_PID_TOLERANCE, USE_SOFTWARE_PID);

        // Motion profile for position moves (USE_MOTION_PROFILE; off: plain PID with the power limit): maximum velocity
        // (deg/s), acceleration and deceleration (deg/s^2), in the positive direction, then in the negative one (NEG_).
        // Down (negative) can be faster: gravity helps. Characterization measures them (with headroom for the PID).
        private static final boolean USE_MOTION_PROFILE         = false;
        public static final double PROFILE_MAX_VEL              = 90.0;
        public static final double PROFILE_MAX_ACCEL            = 180.0;
        public static final double PROFILE_MAX_DECEL            = 180.0;
        public static final double PROFILE_NEG_MAX_VEL          = 120.0;
        public static final double PROFILE_NEG_MAX_ACCEL        = 180.0;
        public static final double PROFILE_NEG_MAX_DECEL        = 240.0;

        // Applies with and without PID control: full power of a strong motor can damage the mechanism.
        public static final double POWER_LIMIT                  = 0.5;
        // Gravity compensation: GRAVITY_KG holds the arm horizontal (HORIZONTAL_POS); at another angle it is
        // GRAVITY_KG*cos(angle - HORIZONTAL_POS). Same units as the feedforward (power). Characterization measures it.
        public static final double HORIZONTAL_POS               = 0.0;
        public static final double GRAVITY_KG                   = 0.075;
    }   //class Params

    // The arm's characterization parameters; getGravity also gives the gravity compensation's cos term.
    private static final CmdMechanismCharacterization.Params charParams =
        CmdMechanismCharacterization.Params.forArm(Params.MIN_POS, Params.MAX_POS, Params.HORIZONTAL_POS)
            .setPowerModel(true)
            .setMaxPower(Params.POWER_LIMIT);

    private final TrcMotor motor;
    // False until an analog absolute encoder gives a valid reading.
    private boolean positionValid = Params.ABS_ENCODER_TYPE != EncoderType.AnalogEncoder;
    // Gravity compensation kG from the Dashboard while tuning, null to use the configured one.
    private Double tuneGravityKg = null;
    // Last power sent by each analog action.
    private double prevMovePower = 0.0;
    private double prevManualPower = 0.0;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again. A
    // CR servo has no current reading.
    private final TrcDataLog.DoubleEntry powerEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/power", null);
    private final TrcDataLog.DoubleEntry posEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pos", "deg");
    private final TrcDataLog.DoubleEntry targetEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/target", "deg");

    /**
     * Constructor: Creates an instance of the object.
     */
    public CrServoArm()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL, ButtonAction.class, AnalogAction.class);

        FrcMotorActuator.Params motorParams = new FrcMotorActuator.Params()
            .setPrimaryMotor(
                Params.PRIMARY_MOTOR_NAME, Params.MOTOR_TYPE, Params.PRIMARY_MOTOR_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED, Params.PRIMARY_MOTOR_CHANNEL, null,
                null)
            // The absolute encoder measures the arm angle: its reading (0 to 1) is scaled to degrees.
            .setExternalEncoder(
                Params.ABS_ENCODER_NAME, Params.ABS_ENCODER_TYPE, Params.ABS_ENCODER_INVERTED, Params.ABS_ENCODER_ID,
                null, false)
            .setPositionScaleAndOffset(
                Params.ABS_ENC_DEG_PER_ROTATION, Params.ABS_ENC_ZERO_POS, Params.ABS_ENC_ZERO_OFFSET)
            .setPositionPresets(Params.POS_PRESET_TOLERANCE, Params.posPresets);

        if (Params.HAS_TWO_MOTORS)
        {
            motorParams.addFollowerMotor(
                Params.FOLLOWER_MOTOR_NAME, Params.MOTOR_TYPE, Params.FOLLOWER_MOTOR_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED, Params.FOLLOWER_MOTOR_CHANNEL, null,
                null);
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
            motor.enableLowerLimitSwitch(Params.LOWER_LIMIT_SWITCH_INVERTED);
        }

        if (Params.HAS_UPPER_LIMIT_SWITCH)
        {
            motor.enableUpperLimitSwitch(Params.UPPER_LIMIT_SWITCH_INVERTED);
        }
        // There is no zero calibration: soft limits protect the arm, with or without limit switches.
        motor.setSoftPositionLimits(Params.MIN_POS, Params.MAX_POS, false);
        addCharacterization(Params.PRIMARY_MOTOR_NAME, motor, charParams);
    }   //CrServoArm

    /**
     * This method returns the created arm motor.
     *
     * @return created arm motor.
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

    /**
     * This method calculates the power required to make the arm gravity neutral at its current angle: kG times
     * cos(angle - HORIZONTAL_POS).
     *
     * @param motor specifies the motor for determining its gravity comp power.
     * @param currPower specifies the current applied PID power (not used).
     * @return calculated compensation power.
     */
    private double getGravityComp(TrcMotor motor, double currPower)
    {
        double kG = tuneGravityKg != null? tuneGravityKg: Params.GRAVITY_KG;

        return kG*charParams.getGravity(motor.getPosition());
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
     * This method starts zero calibrate of the subsystem. It is not called because NEED_ZERO_CAL is off.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        // The absolute encoder always knows the arm angle.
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
        if (tuneItemName.equalsIgnoreCase(Params.PRIMARY_MOTOR_NAME) &&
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
     * This method appends the arm state to its data log entries.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        powerEntry.append(motor.getPower());
        posEntry.append(motor.getPosition());
        targetEntry.append(motor.getPidTarget());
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
                lineNum, "%s: power=%.3f, pos=%.3f/%.3f",
                SUBSYSTEM_NAME, powerEntry.getLastValue(), posEntry.getLastValue(), targetEntry.getLastValue());
        }

        return lineNum + 1;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard if the subsystem owns
     * it. The target is where the arm is, so it doesn't move before the target is changed.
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

}   //class CrServoArm
