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

import java.util.function.DoubleSupplier;

import frclib.motor.FrcCANSparkMax.SparkMaxMotorParams;
import frclib.motor.FrcMotorActuator;
import frclib.motor.FrcMotorActuator.MotorType;
import frclib.sensor.FrcEncoder.EncoderType;
import frclib.subsystem.FrcDifferentialMotorWrist;
import teamcode.RobotParams;
import trclib.controller.TrcTrapezoidProfile;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcDifferentialMotorWrist;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements the Differential Motor Wrist subsystem: a 2-DOF wrist (tilt and rotate) driven by two motors
 * through a differential (bevel gears). Both motors turning the same way tilt the wrist, opposite ways rotate it.
 * Unlike DiffyServoWrist, the motors are under closed-loop control (TrcDifferentialMotorWrist: a PID per axis, with
 * optional motion profiles and tilt gravity compensation), so rotate can go past a position servo's travel (e.g. a
 * full turn).
 * <p>
 * Positions: each motor's position is in wrist degrees (its scale includes its gearing to the wrist), zero at tilt 0
 * and rotate 0, with MOTOR1_INVERTED/MOTOR2_INVERTED set so that positive power on both tilts up, and positive power
 * on motor 1 alone (negative on motor 2) rotates positive.
 * </p>
 * <p>
 * The wrist must power up in its start pose (START_TILT_POS, START_ROTATE_POS). CrServoAbsEncoder drive: the absolute
 * encoders track turns (a servo turns more than one turn over the wrist's travel), so syncPosition must be called once
 * when the robot starts: it waits for settled readings and sets the turn counts from the start pose. Until that
 * succeeds, the wrist refuses position control; power control still works. Motor drive: the encoders start at the start
 * pose at power up, nothing to sync.
 * </p>
 * <p>
 * Options (switches in Params): the drive (CR servos with absolute encoders, or motors), motion profiles, and
 * mounting on the MotorArm (the tilt gravity compensation then follows the arm angle). Turn on the ones the robot
 * has and delete the code of the ones it never will.
 * </p>
 * <p>
 * Tuning (FrcTest Tune Subsystem): the tune items TUNE_TILT_NAME and TUNE_ROTATE_NAME tune each axis' PID and
 * feedforward (tilt also its gravity compensation kG). AltFunc+Start loads the configured values to the Dashboard,
 * Start button moves the axis to the Dashboard target with the Dashboard values (the other axis keeps its target),
 * DpadUp/DpadDown step through the axis presets, Back button stops the wrist. The tune item TUNE_SYNC_NAME
 * (CrServoAbsEncoder drive) syncs the encoders again with the wrist in its start pose (e.g. after a glitch made a turn
 * count wrong): put the wrist in the start pose by hand, then Start button.
 * </p>
 */
public class DiffyMotorWrist extends TrcSubsystem<DiffyMotorWrist.ButtonAction, DiffyMotorWrist.AnalogAction>
{
    /**
     * This enum specifies what a gamepad button can do with this subsystem.
     */
    public enum ButtonAction
    {
        TiltPresetPosUp,
        TiltPresetPosDown,
        RotatePresetPosUp,
        RotatePresetPosDown
    }   //enum ButtonAction

    /**
     * This enum specifies what the analog controls of a gamepad can do with this subsystem.
     */
    public enum AnalogAction
    {
        // Inputs: rotate power, tilt power. When both sticks are released, the wrist holds where it is.
        Move,
        // Same as Move, but the wrist is not held when the sticks are released. It works without a valid wrist
        // position.
        ManualMove
    }   //enum AnalogAction

    public static final String SUBSYSTEM_NAME = "DiffyMotorWrist";
    public static final String TUNE_TILT_NAME = SUBSYSTEM_NAME + ".tilt";
    public static final String TUNE_ROTATE_NAME = SUBSYSTEM_NAME + ".rotate";
    public static final String TUNE_SYNC_NAME = SUBSYSTEM_NAME + ".sync";
    private static final boolean NEED_ZERO_CAL = false;

    /**
     * Specifies how the wrist motors are driven and measured.
     */
    public enum WristDrive
    {
        // CR servos (e.g. Axon) with analog absolute encoders (e.g. the Axon's built-in ones) tracking turns.
        CrServoAbsEncoder,
        // Motors with their built-in encoders.
        Motor
    }   //enum WristDrive

    public static final class Params
    {
        public static final WristDrive WRIST_DRIVE             = WristDrive.CrServoAbsEncoder;
        // Trapezoid motion profiles for moves (both axes); without them, a move is plain PID with the power limit.
        private static final boolean USE_MOTION_PROFILE         = true;
        // The wrist rides on the MotorArm: the tilt gravity compensation follows the arm angle.
        private static final boolean ON_MOTOR_ARM               = false;

        // CR servos run from their own regulated supply: no voltage compensation, brake mode doesn't apply.
        // Motors: the PID gains are in volts (voltage gain) instead of motor voltage compensation.
        public static final MotorType MOTOR_TYPE                =
            WRIST_DRIVE == WristDrive.Motor? MotorType.CanTalonFx: MotorType.CRServo;
        // CanSparkMax only: true for a brushless motor (e.g. NEO).
        public static final SparkMaxMotorParams SPARKMAX_PARAMS = new SparkMaxMotorParams(true);
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = false;
        public static final boolean MOTOR_BRAKE_ENABLED         = WRIST_DRIVE == WristDrive.Motor;
        public static final String MOTOR1_NAME                  = SUBSYSTEM_NAME + ".motor1";
        // CAN ID of a motor or PWM channel of a CR servo.
        public static final int MOTOR1_ID                       = WRIST_DRIVE == WristDrive.Motor?
            RobotParams.HwConfig.CANID_WRIST_MOTOR1: RobotParams.HwConfig.PWM_WRIST_SERVO1;
        public static final boolean MOTOR1_INVERTED             = false;
        public static final String MOTOR2_NAME                  = SUBSYSTEM_NAME + ".motor2";
        public static final int MOTOR2_ID                       = WRIST_DRIVE == WristDrive.Motor?
            RobotParams.HwConfig.CANID_WRIST_MOTOR2: RobotParams.HwConfig.PWM_WRIST_SERVO2;
        public static final boolean MOTOR2_INVERTED             = true;

        // Gearing: motor (servo) turns per wrist tilt turn. Rotate scale: rotate degrees per degree of
        // (motor1 - motor2)/2 (the bevel ratio between the motors' gears and the rotate axis, 1.0 if equal).
        public static final double GEAR_RATIO                   = WRIST_DRIVE == WristDrive.Motor? 25.0: 1.0;
        public static final double ROTATE_SCALE                 = 1.0;

        // CrServoAbsEncoder: the absolute encoders read one servo turn as 0 to 1, so one unit is 360/GEAR_RATIO wrist
        // degrees. ENCx_ZERO_OFFSET is each encoder's reading with the wrist at tilt 0 and rotate 0 (the wrist may
        // power up elsewhere, in its start pose, but within half a servo turn of where the zero offset puts it).
        public static final String ENC1_NAME                    = SUBSYSTEM_NAME + ".encoder1";
        public static final int ENC1_CHANNEL                    = RobotParams.HwConfig.AIN_WRIST_ENCODER1;
        public static final boolean ENC1_INVERTED               = false;
        public static final double ENC1_ZERO_OFFSET             = 0.0;
        public static final String ENC2_NAME                    = SUBSYSTEM_NAME + ".encoder2";
        public static final int ENC2_CHANNEL                    = RobotParams.HwConfig.AIN_WRIST_ENCODER2;
        public static final boolean ENC2_INVERTED               = true;
        public static final double ENC2_ZERO_OFFSET             = 0.0;
        public static final double ENC_DEG_PER_ROTATION         = 360.0/GEAR_RATIO;
        // Glitch guard: the fastest a servo turns, with margin (an Axon reading 0 V for a moment then doesn't count a
        // turn), in encoder revolutions per second.
        public static final double ENC_MAX_SPEED                = 2.0;
        // syncPosition waits up to ENC_WAIT_TIMEOUT for each reading to be above ENC_MIN_VALID_READING (raw, 0 to 1)
        // and stay within ENC_SETTLE_TOLERANCE degrees for ENC_SETTLE_TIME.
        public static final double ENC_MIN_VALID_READING        = 0.002;
        public static final double ENC_SETTLE_TOLERANCE         = 1.0;
        public static final double ENC_SETTLE_TIME              = 0.1;
        public static final double ENC_WAIT_TIMEOUT             = 1.0;

        // Motor: motor encoder rotations to wrist degrees.
        public static final double DEG_PER_ROTATION             = 360.0/GEAR_RATIO;

        // Wrist poses in degrees. Tilt 0 is the zero of the motor positions; TILT_HORIZONTAL_POS is the tilt that is
        // horizontal (with the arm horizontal if ON_MOTOR_ARM). The wrist powers up in the start pose.
        // All the position values need to be determined for the subsystem and update the presets accordingly.
        public static final double TILT_MIN_POS                 = -90.0;
        public static final double TILT_MAX_POS                 = 90.0;
        public static final double ROTATE_MIN_POS               = -180.0;
        public static final double ROTATE_MAX_POS               = 180.0;
        public static final double TILT_HORIZONTAL_POS          = 0.0;
        public static final double START_TILT_POS               = 90.0;
        public static final double START_ROTATE_POS             = 0.0;
        public static final double TURTLE_TILT_POS              = 90.0;
        public static final double TURTLE_ROTATE_POS            = 0.0;
        public static final double POS_PRESET_TOLERANCE         = 5.0;
        public static final double[] tiltPosPresets             = {-90.0, -45.0, 0.0, 45.0, 90.0};
        public static final double[] rotatePosPresets           = {-180.0, -90.0, 0.0, 90.0, 180.0};

        // Axis PIDs; feedforward kS/kV/kA and kG in power units for CR servos (a CR servo's power is not a voltage),
        // in volts with voltage gain for motors. Rotate gains are in rotate degrees.
        public static final boolean VOLTAGE_GAIN                = WRIST_DRIVE == WristDrive.Motor;
        public static final double PID_TOLERANCE                = 1.0;      // in degrees
        public static final double PID_SETTLING                 = 0.1;      // in seconds
        public static final TrcMotor.PidParams tiltPidParams    = new TrcMotor.PidParams()
            .setPidCoefficients(VOLTAGE_GAIN? 0.2: 0.02, 0.0, VOLTAGE_GAIN? 0.005: 0.0005)
            .setFFCoefficients(0.0, 0.0, 0.0)
            .setVoltageGainEnabled(VOLTAGE_GAIN)
            .setPidControlParams(PID_TOLERANCE, PID_SETTLING, true);
        public static final TrcMotor.PidParams rotatePidParams  = new TrcMotor.PidParams()
            .setPidCoefficients(VOLTAGE_GAIN? 0.2: 0.02, 0.0, VOLTAGE_GAIN? 0.005: 0.0005)
            .setFFCoefficients(0.0, 0.0, 0.0)
            .setVoltageGainEnabled(VOLTAGE_GAIN)
            .setPidControlParams(PID_TOLERANCE, PID_SETTLING, true);
        // Tilt gravity compensation: TILT_GRAVITY_KG holds the wrist horizontal, kG*cos(angle from horizontal)
        // elsewhere (same units as the feedforward), 0 for none.
        public static final double TILT_GRAVITY_KG              = 0.0;
        // Per-axis power limits (before mixing into the two motors).
        public static final double TILT_POWER_LIMIT             = 0.8;
        public static final double ROTATE_POWER_LIMIT           = 0.8;
        // USE_MOTION_PROFILE only: maximum velocity (deg/s), acceleration and deceleration (deg/s^2) of each axis
        // (a lower deceleration stops the end effector gently). Tilting down (negative) can have its own limits,
        // e.g. faster since gravity helps; set them equal to the up limits if not.
        public static final double TILT_MAX_VEL                 = 180.0;
        public static final double TILT_MAX_ACCEL               = 720.0;
        public static final double TILT_MAX_DECEL               = 540.0;
        public static final double TILT_DOWN_MAX_VEL            = 240.0;
        public static final double TILT_DOWN_MAX_ACCEL          = 720.0;
        public static final double TILT_DOWN_MAX_DECEL          = 540.0;
        public static final double ROTATE_MAX_VEL               = 360.0;
        public static final double ROTATE_MAX_ACCEL             = 1440.0;
        public static final double ROTATE_MAX_DECEL             = 1080.0;
    }   //class Params

    public final TrcDifferentialMotorWrist wrist;
    // Last powers sent by each analog action.
    private final double[] prevMovePowers = new double[2];
    private final double[] prevManualPowers = new double[2];
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again. A
    // target is the position when not in position control. CR servos have no current reading.
    private final TrcDataLog.DoubleEntry tiltPosEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tiltPos", "deg");
    private final TrcDataLog.DoubleEntry tiltTargetEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tiltTarget", "deg");
    private final TrcDataLog.DoubleEntry tiltPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tiltPower", null);
    private final TrcDataLog.DoubleEntry rotatePosEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/rotatePos", "deg");
    private final TrcDataLog.DoubleEntry rotateTargetEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/rotateTarget", "deg");
    private final TrcDataLog.DoubleEntry rotatePowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/rotatePower", null);
    private final TrcDataLog.DoubleEntry motor1CurrentEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/motor1/current", "A");
    private final TrcDataLog.DoubleEntry motor2CurrentEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/motor2/current", "A");

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param armAngleSupplier specifies the method that returns the MotorArm's angle above horizontal in degrees
     *        (ON_MOTOR_ARM only), null if there is no MotorArm.
     */
    public DiffyMotorWrist(DoubleSupplier armAngleSupplier)
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL, ButtonAction.class, AnalogAction.class);

        TrcDifferentialMotorWrist.WristParams wristParams = new TrcDifferentialMotorWrist.WristParams()
            .setTiltPidParams(Params.tiltPidParams)
            .setRotatePidParams(Params.rotatePidParams)
            .setRotateScale(Params.ROTATE_SCALE)
            .setTiltGravityComp(
                Params.TILT_GRAVITY_KG, Params.TILT_HORIZONTAL_POS, Params.ON_MOTOR_ARM? armAngleSupplier: null)
            .setPositionLimits(Params.TILT_MIN_POS, Params.TILT_MAX_POS, Params.ROTATE_MIN_POS, Params.ROTATE_MAX_POS)
            .setPowerLimits(Params.TILT_POWER_LIMIT, Params.ROTATE_POWER_LIMIT)
            .setPosPresets(Params.POS_PRESET_TOLERANCE, Params.tiltPosPresets, Params.rotatePosPresets)
            // The absolute encoders must be synced at the start pose before position control (syncPosition).
            .setPositionSyncRequired(Params.WRIST_DRIVE == WristDrive.CrServoAbsEncoder);
        if (Params.WRIST_DRIVE == WristDrive.CrServoAbsEncoder)
        {
            wristParams.setEncoderMaxSpeed(Params.ENC_MAX_SPEED);
        }

        if (Params.USE_MOTION_PROFILE)
        {
            wristParams
                .setTiltMotionProfile(
                    new TrcTrapezoidProfile(Params.TILT_MAX_VEL, Params.TILT_MAX_ACCEL, Params.TILT_MAX_DECEL)
                        .setNegativeDirectionLimits(
                            Params.TILT_DOWN_MAX_VEL, Params.TILT_DOWN_MAX_ACCEL, Params.TILT_DOWN_MAX_DECEL))
                .setRotateMotionProfile(
                    new TrcTrapezoidProfile(Params.ROTATE_MAX_VEL, Params.ROTATE_MAX_ACCEL, Params.ROTATE_MAX_DECEL));
        }

        FrcDifferentialMotorWrist.Params params = new FrcDifferentialMotorWrist.Params()
            .setMotors(
                createMotorParams(
                    Params.MOTOR1_NAME, Params.MOTOR1_ID, Params.MOTOR1_INVERTED, Params.ENC1_NAME,
                    Params.ENC1_CHANNEL, Params.ENC1_INVERTED, Params.ENC1_ZERO_OFFSET, getStartMotor1Position()),
                createMotorParams(
                    Params.MOTOR2_NAME, Params.MOTOR2_ID, Params.MOTOR2_INVERTED, Params.ENC2_NAME,
                    Params.ENC2_CHANNEL, Params.ENC2_INVERTED, Params.ENC2_ZERO_OFFSET, getStartMotor2Position()))
            .setWristParams(wristParams);
        wrist = new FrcDifferentialMotorWrist(SUBSYSTEM_NAME, params).getWrist();
    }   //DiffyMotorWrist

    /**
     * This method creates the parameters of a wrist motor with its position sensor in wrist degrees.
     *
     * @param motorName specifies the motor name.
     * @param motorId specifies the CAN ID of a motor or the PWM channel of a CR servo.
     * @param motorInverted specifies true if the motor is inverted.
     * @param encName specifies the absolute encoder name (CrServoAbsEncoder).
     * @param encChannel specifies the analog channel of the absolute encoder (CrServoAbsEncoder).
     * @param encInverted specifies true if the absolute encoder is inverted (CrServoAbsEncoder).
     * @param encZeroOffset specifies the absolute encoder reading at tilt 0 and rotate 0 (CrServoAbsEncoder).
     * @param startPos specifies the motor position at the start pose (Motor: the encoder reads 0 there).
     * @return motor parameters.
     */
    private static FrcMotorActuator.Params createMotorParams(
        String motorName, int motorId, boolean motorInverted, String encName, int encChannel, boolean encInverted,
        double encZeroOffset, double startPos)
    {
        FrcMotorActuator.Params motorParams = new FrcMotorActuator.Params()
            .setPrimaryMotor(
                motorName, Params.MOTOR_TYPE, motorInverted, Params.MOTOR_VOLTCOMP_ENABLED,
                Params.MOTOR_BRAKE_ENABLED, motorId, null, Params.SPARKMAX_PARAMS);

        if (Params.WRIST_DRIVE == WristDrive.CrServoAbsEncoder)
        {
            // Wrapped: the encoder counts the turns (the servo turns more than one turn over the travel).
            motorParams
                .setExternalEncoder(encName, EncoderType.AnalogEncoder, encInverted, encChannel, null, true)
                .setPositionScaleAndOffset(Params.ENC_DEG_PER_ROTATION, 0.0, encZeroOffset);
        }
        else
        {
            motorParams.setPositionScaleAndOffset(Params.DEG_PER_ROTATION, startPos);
        }

        return motorParams;
    }   //createMotorParams

    /**
     * This method returns motor 1's position at the start pose.
     *
     * @return motor 1 position at the start pose in wrist degrees.
     */
    private static double getStartMotor1Position()
    {
        return Params.START_TILT_POS + Params.START_ROTATE_POS/Params.ROTATE_SCALE;
    }   //getStartMotor1Position

    /**
     * This method returns motor 2's position at the start pose.
     *
     * @return motor 2 position at the start pose in wrist degrees.
     */
    private static double getStartMotor2Position()
    {
        return Params.START_TILT_POS - Params.START_ROTATE_POS/Params.ROTATE_SCALE;
    }   //getStartMotor2Position

    /**
     * This method syncs the wrist positions with the wrist in its start pose (CrServoAbsEncoder; it does nothing for
     * Motor). Robot calls it once when the robot starts. It blocks for up to ENC_WAIT_TIMEOUT per servo.
     *
     * @return true if the wrist position is valid (position control allowed), false otherwise.
     */
    public boolean syncPosition()
    {
        boolean valid = true;

        if (Params.WRIST_DRIVE == WristDrive.CrServoAbsEncoder)
        {
            valid = wrist.syncPosition(
                new TrcMotor.SyncParams()
                    .setSettling(Params.ENC_SETTLE_TOLERANCE, Params.ENC_SETTLE_TIME, Params.ENC_WAIT_TIMEOUT)
                    .setMinValidRawReading(Params.ENC_MIN_VALID_READING),
                Params.START_TILT_POS, Params.START_ROTATE_POS);
        }

        return valid;
    }   //syncPosition

    /**
     * This method checks if position control is allowed (syncPosition succeeded), and logs a warning if not.
     *
     * @param operation specifies the refused operation, for the warning.
     * @return true if position control is allowed, false otherwise.
     */
    private boolean checkPositionValid(String operation)
    {
        boolean valid = wrist.isPositionValid();

        if (!valid)
        {
            wrist.tracer.traceWarn(instanceName, "%s refused: wrist position not valid (see syncPosition).", operation);
        }

        return valid;
    }   //checkPositionValid

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations: the wrist stops (zero power).
     */
    @Override
    public void cancel()
    {
        wrist.cancel();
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
        // No zero calibration: the wrist powers up in its start pose (see syncPosition).
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        if (checkPositionValid("resetState"))
        {
            wrist.setPosition(Params.TURTLE_TILT_POS, Params.TURTLE_ROTATE_POS);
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
                case TiltPresetPosUp:
                    wrist.tiltPresetPositionUp(null);
                    break;

                case TiltPresetPosDown:
                    wrist.tiltPresetPositionDown(null);
                    break;

                case RotatePresetPosUp:
                    wrist.rotatePresetPositionUp(null);
                    break;

                case RotatePresetPosDown:
                    wrist.rotatePresetPositionDown(null);
                    break;
            }
            wrist.tracer.traceInfo(instanceName, ">>>>> " + action);
        }
    }   //subsystemAction

    /**
     * This method performs an analog action. The sticks drive rotate and tilt by power within the position limits
     * (with the tilt gravity compensation).
     *
     * @param action specifies the analog action to perform.
     * @param inputs specifies the values of the analog controls in the order described by the action.
     */
    @Override
    public void subsystemControl(AnalogAction action, double... inputs)
    {
        // The power limits protect the mechanism from strong motors.
        double rotatePower = inputs[0]*Params.ROTATE_POWER_LIMIT;
        double tiltPower = inputs[1]*Params.TILT_POWER_LIMIT;
        double[] prevPowers = action == AnalogAction.Move? prevMovePowers: prevManualPowers;

        // Only when a stick has moved, so a stick at rest doesn't stop a preset or an auto task.
        if (rotatePower != prevPowers[0] || tiltPower != prevPowers[1])
        {
            if (action == AnalogAction.Move && rotatePower == 0.0 && tiltPower == 0.0 && wrist.isPositionValid())
            {
                // Released: hold the current pose.
                wrist.setPosition(wrist.getTiltPosition(), wrist.getRotatePosition());
            }
            else
            {
                wrist.setPower(tiltPower, rotatePower);
            }
            prevPowers[0] = rotatePower;
            prevPowers[1] = tiltPower;
        }
    }   //subsystemControl

    /**
     * This method is called to move the tune item after its tune parameters were applied from the Dashboard (except
     * for Stop): for an axis item, GoToTarget moves the axis to the Dashboard target (the other axis keeps its
     * target), NextTargetUp/NextTargetDown to the next axis preset, Stop stops the wrist. For the sync item,
     * GoToTarget syncs the encoders with the wrist in its start pose. Only Stop and sync work without a valid
     * position.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        boolean tiltItem = tuneItemName.equalsIgnoreCase(TUNE_TILT_NAME);

        if (tuneItemName.equalsIgnoreCase(TUNE_SYNC_NAME))
        {
            if (action == TuneAction.GoToTarget)
            {
                syncPosition();
            }
            else if (action == TuneAction.Stop)
            {
                wrist.cancel();
            }
        }
        else if ((tiltItem || tuneItemName.equalsIgnoreCase(TUNE_ROTATE_NAME)) &&
                 (action == TuneAction.Stop || checkPositionValid("tuneSubsystem " + action)))
        {
            switch (action)
            {
                case GoToTarget:
                    if (tiltItem)
                    {
                        wrist.setPosition(getTuneTarget(), null);
                    }
                    else
                    {
                        wrist.setPosition(null, getTuneTarget());
                    }
                    break;

                case NextTargetUp:
                case NextTargetDown:
                    // Move to the next preset and show it on the Dashboard.
                    boolean up = action == TuneAction.NextTargetUp;
                    if (tiltItem && up)
                    {
                        wrist.tiltPresetPositionUp(null);
                    }
                    else if (tiltItem)
                    {
                        wrist.tiltPresetPositionDown(null);
                    }
                    else if (up)
                    {
                        wrist.rotatePresetPositionUp(null);
                    }
                    else
                    {
                        wrist.rotatePresetPositionDown(null);
                    }
                    Double target = tiltItem? wrist.getTiltTarget(): wrist.getRotateTarget();
                    if (target != null)
                    {
                        dashboard.putNumber(DBKEY_TUNE_TARGET, target);
                    }
                    break;

                case Stop:
                    wrist.cancel();
                    break;
            }
        }
        wrist.tracer.traceInfo(
            instanceName, "Tune %s: action=%s, target=%.3f", tuneItemName, action, getTuneTarget());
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
     * This method appends the wrist state to its data log entries.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        double tiltPos = wrist.getTiltPosition();
        double rotatePos = wrist.getRotatePosition();
        Double tiltTarget = wrist.getTiltTarget();
        Double rotateTarget = wrist.getRotateTarget();

        tiltPosEntry.append(tiltPos);
        tiltTargetEntry.append(tiltTarget != null? tiltTarget: tiltPos);
        tiltPowerEntry.append(wrist.getTiltPower());
        rotatePosEntry.append(rotatePos);
        rotateTargetEntry.append(rotateTarget != null? rotateTarget: rotatePos);
        rotatePowerEntry.append(wrist.getRotatePower());
        if (slowLoop && Params.WRIST_DRIVE == WristDrive.Motor)
        {
            // Reading the currents is slow: slow loop only.
            motor1CurrentEntry.append(wrist.getMotor1().getCurrent());
            motor2CurrentEntry.append(wrist.getMotor2().getCurrent());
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
                lineNum, "%s: tilt(pwr/pos/target)=%.2f/%.1f/%.1f, rotate=%.2f/%.1f/%.1f, valid=%s",
                SUBSYSTEM_NAME, tiltPowerEntry.getLastValue(), tiltPosEntry.getLastValue(),
                tiltTargetEntry.getLastValue(), rotatePowerEntry.getLastValue(), rotatePosEntry.getLastValue(),
                rotateTargetEntry.getLastValue(), wrist.isPositionValid());
        }

        return lineNum + 1;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(TUNE_TILT_NAME))
        {
            putTuneParams(
                wrist.getTiltPidParams(), wrist.getTiltPosition(), wrist::getTiltPosition,
                () -> wrist.getTiltTarget() != null? wrist.getTiltTarget(): wrist.getTiltPosition());
            dashboard.putNumber(DBKEY_TUNE_GRAVITY, wrist.getTiltGravityKG());
        }
        else if (tuneItemName.equalsIgnoreCase(TUNE_ROTATE_NAME))
        {
            putTuneParams(
                wrist.getRotatePidParams(), wrist.getRotatePosition(), wrist::getRotatePosition,
                () -> wrist.getRotateTarget() != null? wrist.getRotateTarget(): wrist.getRotatePosition());
        }
    }   //updateParamsToDashboard

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item. It doesn't move the item (see
     * tuneSubsystem).
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(TUNE_TILT_NAME))
        {
            TrcMotor.PidParams pidParams = getTuneParams();
            wrist.setTiltPidParams(pidParams);
            wrist.setTiltGravityKG(getTuneGravity());
            wrist.tracer.traceInfo(
                instanceName, "Tune %s: pidParams=%s, kG=%.3f", tuneItemName, pidParams,
                getTuneGravity());
        }
        else if (tuneItemName.equalsIgnoreCase(TUNE_ROTATE_NAME))
        {
            TrcMotor.PidParams pidParams = getTuneParams();
            wrist.setRotatePidParams(pidParams);
            wrist.tracer.traceInfo(instanceName, "Tune %s: pidParams=%s", tuneItemName, pidParams);
        }
    }   //updateParamsFromDashboard

}   //class DiffyMotorWrist
