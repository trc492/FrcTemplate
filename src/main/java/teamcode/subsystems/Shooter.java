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

import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;

import frclib.driverio.FrcChoiceMenu;
import frclib.driverio.FrcDashboard;
import frclib.motor.FrcCANSparkMax.SparkMaxMotorParams;
import frclib.motor.FrcMotorActuator;
import frclib.motor.FrcMotorActuator.MotorType;
import frclib.motor.FrcServoActuator;
import frclib.sensor.FrcEncoder.EncoderType;
import teamcode.FrcAuto;
import teamcode.Robot;
import teamcode.RobotParams;
import trclib.command.CmdMechanismCharacterization;
import trclib.controller.TrcMotorModel;
import trclib.controller.TrcTrapezoidProfile;
import trclib.dataprocessor.TrcDiscreteValue;
import trclib.dataprocessor.TrcLookupTable;
import trclib.motor.TrcMotor;
import trclib.motor.TrcServo;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcShootSequencer;
import trclib.subsystem.TrcShooter;
import trclib.subsystem.TrcShooterAimer;
import trclib.subsystem.TrcSubsystem;
import trclib.timer.TrcTimer;
import trclib.vision.TrcVision;

/**
 * This class implements a Shooter Subsystem: a flywheel (one or two motors) shoots the game element, optionally from a
 * turret (pan) and with an adjustable hood (tilt). A feeder (a transfer motor or a servo gate) pushes the elements
 * into the flywheel, optionally with a loader (the intake) bringing the next one up. It is built from the library's
 * TrcShooter (flywheel, pan, tilt), TrcShooterAimer (where to aim: odometry or vision, the shoot table, shooting on
 * the move) and TrcShootSequencer (feeding the elements one by one, detecting each shot from the flywheel dip).
 * <p>
 * A pan or tilt with only the motor's own encoder is zero calibrated (it stalls against its hard stop). Until the pan
 * angle is valid, the turret refuses position control (ManualMove still works). Target tracking (ToggleTargetTracking,
 * or TaskAutoShoot) keeps the turret, hood and flywheel aimed; shoot runs the feed sequence.
 * </p>
 * <p>
 * Options (switches): a second flywheel motor (following the first, or independent for spin); the pan (HAS_PAN) and the
 * tilt (HAS_TILT), what drives each of them and measures its angle (PAN_DRIVE, TILT_DRIVE, see PanTiltDrive), and their
 * followers; the feeder (FEEDER: none, a transfer motor, or a servo gate) and the loader (HAS_LOADER); a camera on the
 * turret (CAMERA_ON_TURRET). Set the ones the robot has and delete the code of the ones it never will; a switch that
 * stays can turn a feature off while its hardware isn't built yet or while debugging, and the shooter still works
 * without it.
 * </p>
 * <p>
 * Angles: pan in degrees in the robot frame, counter-clockwise positive (seen from above), 0 = facing the robot's
 * front; tilt in degrees, larger = steeper. Flywheel velocity in RPM.
 * </p>
 * <p>
 * Tuning (FrcTest Tune Subsystem): tune items ShootMotorParams.MOTOR1_NAME (flywheel velocity PID; with an independent
 * second motor also MOTOR2_NAME), PanMotorParams.MOTOR_NAME and TiltMotorParams.MOTOR_NAME (position PID), each with a
 * characterization item (its name + ".Characterize": Start button runs it, any button stops it, a usable result is
 * loaded into the manual item). The shoot table is tuned with FrcTest "Tune Shoot Table": set the flywheel RPM and tilt
 * on the Dashboard, aim the turret by hand, shoot, and record the distance, RPM and tilt of the shots that go in.
 * </p>
 */
public class Shooter extends TrcSubsystem<Shooter.ButtonAction, Shooter.AnalogAction> implements Mechanism
{
    /**
     * This enum specifies what a gamepad button can do with this subsystem.
     */
    public enum ButtonAction
    {
        // TaskAutoShoot: aims by target tracking, then shoots.
        ToggleAutoShoot,
        // Shoots with the adjustable flywheel velocity, where the turret and hood are (see ManualShootParams).
        ToggleManualShoot,
        ToggleManualTransfer,
        ToggleTargetTracking,
        IncShooterVelocity,
        DecShooterVelocity,
        IncShooterVelIncrement,
        DecShooterVelIncrement
    }   //enum ButtonAction

    /**
     * This enum specifies what the analog controls of a gamepad can do with this subsystem.
     */
    public enum AnalogAction
    {
        // Inputs: tilt power (positive raises the hood), pan power (positive turns counter-clockwise). Uses PID
        // control: they stop at the ends of their travel and hold.
        Move,
        // Same as Move without PID control. It works without a valid pan angle.
        ManualMove
    }   //enum AnalogAction

    public static final String SUBSYSTEM_NAME = "Shooter";

    /**
     * This enum specifies what drives the pan or tilt and measures its angle.
     */
    public enum PanTiltDrive
    {
        // Motor with its built-in encoder, zero calibrated by stalling against a hard stop.
        MotorEncoder,
        // Motor with an absolute encoder on the turret or hood, on the CAN bus or an analog input (e.g. a CANcoder). It
        // measures the angle instead of the motor encoder. No zero calibration.
        MotorAbsEncoder,
        // SPARK MAX with an absolute encoder wired to its data port (e.g. a REV Through Bore), which measures the angle
        // instead of the motor encoder. No zero calibration.
        SparkMaxAbsEncoder,
        // Same as SparkMaxAbsEncoder, but the motor encoder measures the angle (finer resolution), synced from the
        // absolute encoder when the robot is turned on.
        SparkMaxSyncedEncoder,
        // CR servo (e.g. Axon) with an absolute encoder measuring the angle. No zero calibration.
        CrServoAbsEncoder
    }   //enum PanTiltDrive

    /**
     * This enum specifies the feeder that pushes the game element into the flywheel.
     */
    public enum Feeder
    {
        // No feeder: shoot only aims (e.g. a single preloaded element fed by hand).
        None,
        // Transfer motor (wheel or belt): feeds at the sequencer's speeds and can reverse to unjam.
        Motor,
        // Servo gate: opens to let the elements through (no speed control, can't reverse).
        ServoGate
    }   //enum Feeder

    // Pan (turret).
    private static final boolean HAS_PAN = true;
    public static final PanTiltDrive PAN_DRIVE = PanTiltDrive.MotorEncoder;
    // Tilt (hood).
    private static final boolean HAS_TILT = true;
    public static final PanTiltDrive TILT_DRIVE = PanTiltDrive.MotorEncoder;
    // Feeder, and the loader (the intake brings the next element up to the feeder, Robot.intake).
    private static final Feeder FEEDER = Feeder.Motor;
    private static final boolean HAS_LOADER = true;
    // Camera 1 is on the turret (it turns with the pan): vision targets are relative to the turret, and Vision computes
    // where the camera was when a frame was taken (getTurretCameraPose).
    public static final boolean CAMERA_ON_TURRET = false;
    // A pan or tilt without an absolute encoder needs zero calibration.
    private static final boolean NEED_ZERO_CAL =
        HAS_PAN && PAN_DRIVE == PanTiltDrive.MotorEncoder || HAS_TILT && TILT_DRIVE == PanTiltDrive.MotorEncoder;

    // Analog absolute encoder: a reading below this means that the encoder has no power. The encoder in an Axon servo
    // gets its power from the servo.
    private static final double ABS_ENC_MIN_VALID_READING = 0.002;
    // How long the pan angles are remembered (CAMERA_ON_TURRET), longer than the latency of a camera frame.
    private static final double PAN_HISTORY_TIME = 1.0;             // in seconds

    // Dashboard keys: the settings for shooting, and the values for FrcTest "Tune Shoot Table".
    public static final String DBKEY_INTERPOLATION = SUBSYSTEM_NAME + "/Interpolation";         //Choices
    public static final String DBKEY_USE_SOTM = SUBSYSTEM_NAME + "/UseSOTM";                    //Boolean
    public static final String DBKEY_AIM_BY_VISION = SUBSYSTEM_NAME + "/AimByVision";           //Boolean
    public static final String DBKEY_AIM_TIMEOUT = SUBSYSTEM_NAME + "/AutoShootAimTimeout";     //Number
    public static final String DBKEY_USE_BANG_BANG = SUBSYSTEM_NAME + "/UseBangBang";           //Boolean
    public static final String DBKEY_USE_METERED_FEED = SUBSYSTEM_NAME + "/UseMeteredFeed";     //Boolean
    public static final String DBKEY_TUNE_TARGET_DISTANCE = SUBSYSTEM_NAME + "/TuneTable/TargetDistance";   //Number
    public static final String DBKEY_TUNE_FLYWHEEL_RPM = SUBSYSTEM_NAME + "/TuneTable/FlywheelRPM";         //Number
    public static final String DBKEY_TUNE_FLYWHEEL2_RPM = SUBSYSTEM_NAME + "/TuneTable/Flywheel2RPM";       //Number
    public static final String DBKEY_TUNE_TILT_ANGLE = SUBSYSTEM_NAME + "/TuneTable/TiltAngle";             //Number
    public static final String DBKEY_TUNE_METERED_FEED = SUBSYSTEM_NAME + "/TuneTable/UseMeteredFeed";      //Boolean

    /**
     * This class contains the start values of the settings on the Dashboard.
     */
    public static final class DefaultSettings
    {
        // Shooting on the move.
        public static final boolean USE_SOTM                    = true;
        // Aim by vision, otherwise by odometry.
        public static final boolean AIM_BY_VISION               = false;
        // Max time in seconds AutoShoot waits for pan and tilt to be on target before it shoots anyway.
        public static final double AIM_TIMEOUT                  = 1.5;
        // Bang-bang flywheel recovery after a shot.
        public static final boolean USE_BANG_BANG               = true;
        // Feed one element at a time, otherwise continuously.
        public static final boolean USE_METERED_FEED            = true;
    }   //class DefaultSettings

    public static final class ShootMotorParams
    {
        // Second flywheel motor.
        private static final boolean HAS_TWO_SHOOT_MOTORS       = false;
        // HAS_TWO_SHOOT_MOTORS only: true if motor 2 follows motor 1 (same flywheel, or two wheels at one speed),
        // false if it runs at its own RPM (e.g. top and bottom wheels at different speeds for spin), with its own PID.
        private static final boolean SHOOT_MOTOR2_IS_FOLLOWER   = true;

        // CanTalonFx, CanSparkMax etc.
        public static final MotorType MOTOR_TYPE                = MotorType.CanTalonFx;
        // CanSparkMax only: true for a brushless motor (e.g. NEO).
        public static final SparkMaxMotorParams SPARKMAX_PARAMS = new SparkMaxMotorParams(true);
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_ENABLED         = false;
        public static final String MOTOR1_NAME                  = SUBSYSTEM_NAME + ".ShootMotor1";
        public static final int MOTOR1_ID                       = RobotParams.HwConfig.CANID_SHOOTER_MOTOR1;
        public static final boolean MOTOR1_INVERTED             = false;
        // HAS_TWO_SHOOT_MOTORS only.
        public static final String MOTOR2_NAME                  = SUBSYSTEM_NAME + ".ShootMotor2";
        public static final int MOTOR2_ID                       = RobotParams.HwConfig.CANID_SHOOTER_MOTOR2;
        public static final boolean MOTOR2_INVERTED             = true;
        // Independent motor 2: the ratio of its RPM to motor 1's when aiming (the shoot table gives motor 1's).
        public static final double MOTOR2_RPM_RATIO             = 0.8;

        // Velocity PID in revolutions per second (REV_PER_ROTATION scales the encoder to flywheel
        // revolutions). The gains are for the PID control of the motor controller, in the units of its motor type. To
        // get them from volts, use characterization.
        public static final double PID_TOLERANCE                = 1.0;      // in RPS (60 RPM)
        public static final boolean USE_SOFTWARE_PID            = false;
        public static final TrcMotor.PidParams motorPidParams   = new TrcMotor.PidParams()
            .setPidCoefficients(0.96, 0.0, 0.0, 0.0, 0.0)
            .setFFCoefficients(0.2, 0.118, 0.02)
            .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID);
        // Independent motor 2 only: it may not be identical to motor 1, so it has its own PID.
        public static final TrcMotor.PidParams motor2PidParams  = new TrcMotor.PidParams()
            .setPidCoefficients(0.96, 0.0, 0.0, 0.0, 0.0)
            .setFFCoefficients(0.2, 0.118, 0.02)
            .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID);

        public static final double GEAR_RATIO                   = 1.0;      // flywheel turns per motor turn
        public static final double REV_PER_ROTATION             = GEAR_RATIO;
        // Delay in seconds to turn the flywheel off after a manual shoot.
        public static final double OFF_DELAY                    = 0.5;
        // Flywheel velocity for manual shoot and tuning, adjustable with the gamepad (TrcDiscreteValue).
        public static final double MIN_VEL                      = 10.0;     // in RPM
        public static final double MAX_VEL                      = 6000.0;   // in RPM
        public static final double MIN_VEL_INC                  = 1.0;      // in RPM
        public static final double MAX_VEL_INC                  = 1000.0;   // in RPM
        public static final double DEF_VEL                      = 2200.0;   // in RPM
        public static final double DEF_VEL_INC                  = 100.0;    // in RPM
        // Delay in seconds from aiming to the element leaving the shooter (shooting on the move).
        public static final double EXIT_DELAY                   = 0.0;

        // Shot detection (TrcShootSequencer): a shot is a flywheel dip of more than VEL_TRIGGER_THRESHOLD RPM (above
        // the steady-state noise) for VEL_TRIGGER_SETTLING seconds; back up to speed within VEL_RECOVER_TOLERANCE.
        public static final double VEL_TRIGGER_THRESHOLD        = 150.0;    // in RPM
        public static final double VEL_RECOVER_TOLERANCE        = 50.0;     // in RPM
        public static final double VEL_TRIGGER_SETTLING         = 0.01;     // in seconds
        // Bang-bang recovery after a shot (Dashboard UseBangBang): low/high power until the RPM
        // error is below BANGBANG_EXIT_ERROR, then the PID takes over.
        public static final double BANGBANG_LOW_POWER           = 0.0;
        public static final double BANGBANG_HIGH_POWER          = 1.0;
        public static final double BANGBANG_EXIT_ERROR          = 0.0;      // in RPM
        // Metered feed (one element at a time, Dashboard UseMeteredFeed):
        // - feed speeds (fraction of full speed): gentler for the first element and the later ones, so two touching
        //   elements don't leave together;
        public static final double METERED_FIRST_FEED_POWER     = 0.7;
        public static final double METERED_FEED_POWER           = 0.7;
        // - loader (HAS_LOADER): pulse before the first element, time to bring the next element up after a shot
        //   (about the flywheel recovery time), and how long it keeps running after a feed starts (hand-off);
        public static final double METERED_FIRST_LOAD_TIME      = 0.0;      // in seconds, 0 to feed right away
        public static final double METERED_LOAD_TIME            = 0.2;      // in seconds
        public static final double METERED_FEED_LOADER_OVERLAP  = 0.05;     // in seconds, 0 to disable
        // - feed gate: start a feed only when the RPM is within the tolerance (every element starts from the same
        //   speed), or after the maximum wait; a tolerance of 0 disables it;
        public static final double METERED_FEED_RPM_TOLERANCE   = 50.0;     // in RPM
        public static final double METERED_FEED_GATE_MAX_WAIT   = 0.3;      // in seconds
        // - jam handling (times from the feed start): assist (loader on, feeder full speed), unjam (reverse briefly;
        //   a servo gate can't reverse, so it is off with a gate), and end the shoot if no shot (no elements left);
        public static final double METERED_FEED_ASSIST_DELAY    = 0.4;      // in seconds, 0 to disable
        public static final double METERED_FEED_UNJAM_DELAY     = 1.0;      // in seconds, 0 to disable
        public static final double METERED_UNJAM_TIME           = 0.15;     // in seconds
        public static final double METERED_FIRST_FEED_TIMEOUT   = 3.0;      // in seconds
        public static final double METERED_FEED_TIMEOUT         = 3.0;      // in seconds
        // - double shot: if the RPM rises DOUBLE_DIP_RISE after a dip and falls DOUBLE_DIP_DROP before it recovers,
        //   count an extra element (DOUBLE_DIP_DROP of 0 disables it).
        public static final double DOUBLE_DIP_RISE              = 80.0;     // in RPM
        public static final double DOUBLE_DIP_DROP              = 130.0;    // in RPM
    }   //class ShootMotorParams

    public static final class PanMotorParams
    {
        // Second pan motor driving the turret together with the first (it follows the first).
        private static final boolean HAS_PAN_FOLLOWER           = false;

        // PAN_DRIVE: a motor or a CR servo, which has no voltage compensation or brake mode (it runs from its own
        // regulated supply), and whose gains are in power units.
        private static final boolean IS_CR_SERVO                = PAN_DRIVE == PanTiltDrive.CrServoAbsEncoder;
        private static final boolean IS_SPARK_MAX               =
            PAN_DRIVE == PanTiltDrive.SparkMaxAbsEncoder || PAN_DRIVE == PanTiltDrive.SparkMaxSyncedEncoder;
        public static final MotorType MOTOR_TYPE                =
            IS_CR_SERVO? MotorType.CRServo: IS_SPARK_MAX? MotorType.CanSparkMax: MotorType.CanTalonFx;
        // CanSparkMax only: true for a brushless motor (e.g. NEO).
        public static final SparkMaxMotorParams SPARKMAX_PARAMS = new SparkMaxMotorParams(true);
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = !IS_CR_SERVO;
        public static final boolean MOTOR_BRAKE_ENABLED         = !IS_CR_SERVO;
        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".PanMotor";
        // CAN ID of a motor or PWM channel of a CR servo.
        public static final int MOTOR_ID                        =
            IS_CR_SERVO? RobotParams.HwConfig.PWM_PAN_SERVO: RobotParams.HwConfig.CANID_PAN_MOTOR;
        // Set so positive power turns the turret counter-clockwise (the angle increases).
        public static final boolean MOTOR_INVERTED              = false;
        // HAS_PAN_FOLLOWER only.
        public static final String FOLLOWER_NAME                = SUBSYSTEM_NAME + ".PanFollower";
        public static final int FOLLOWER_ID                     =
            IS_CR_SERVO? RobotParams.HwConfig.PWM_PAN_FOLLOWER: RobotParams.HwConfig.CANID_PAN_FOLLOWER;
        public static final boolean FOLLOWER_INVERTED           = false;

        // Travel: hard stops behind the robot; POS_OFFSET is the angle at the zero calibration hard stop
        // (MotorEncoder). Soft limits are inside the hard stops.
        // All the position values need to be determined for the subsystem and update posPresets accordingly.
        public static final double POS_OFFSET                   = -170.0;
        public static final double MIN_POS                      = -165.0;
        public static final double MAX_POS                      = 165.0;
        public static final double FRONT_POS                    = 0.0;
        public static final double POS_PRESET_TOLERANCE         = 10.0;
        public static final double[] posPresets                 = {MIN_POS, -90.0, FRONT_POS, 90.0, MAX_POS};
        // Motion profile for position moves (USE_MOTION_PROFILE; off: plain PID with the power limit): maximum velocity
        // (deg/s), acceleration and deceleration (deg/s^2), in the positive direction, then in the negative one (NEG_).
        // Suspended while tracking a target (see
        // TrcShooter.setMotionProfileWhileTracking). Characterization measures them (with headroom for the PID).
        private static final boolean USE_MOTION_PROFILE         = false;
        public static final double PROFILE_MAX_VEL              = 180.0;
        public static final double PROFILE_MAX_ACCEL            = 360.0;
        public static final double PROFILE_MAX_DECEL            = 360.0;
        public static final double PROFILE_NEG_MAX_VEL          = 180.0;
        public static final double PROFILE_NEG_MAX_ACCEL        = 360.0;
        public static final double PROFILE_NEG_MAX_DECEL        = 360.0;

        public static final double POWER_LIMIT                  = 0.5;

        // Position PID and feedforward: in volts, in power units for a CR servo. The feedforward kS (static friction)
        // is phased in over the static friction ramp past the hold deadband.
        public static final double PID_TOLERANCE                = 2.0;      // in degrees
        // The PID control of the motor controller can't use MotorAbsEncoder, the hold deadband or USE_MOTION_PROFILE.
        public static final boolean USE_SOFTWARE_PID            = true;
        public static final TrcMotor.PidParams motorPidParams   = new TrcMotor.PidParams()
            .setPidCoefficients(IS_CR_SERVO? 0.015: 0.3, 0.0, IS_CR_SERVO? 0.0005: 0.006, 0.0, 0.0)
            .setFFCoefficients(IS_CR_SERVO? 0.0: 0.22, 0.0, 0.0)
            .setVoltageGainEnabled(!IS_CR_SERVO)
            .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID)
            .setHoldDeadband(3.0)
            .setStaticFrictionRamp(3.0);

        // MotorEncoder, SparkMaxSyncedEncoder: motor encoder.
        public static final double GEAR_RATIO                   = 40.0;     // motor turns per turret turn
        public static final double DEG_PER_ROTATION             = 360.0/GEAR_RATIO;
        // MotorEncoder: zero calibration into the hard stop at POS_OFFSET (its direction decides which hard stop), and
        // stall detection.
        public static final double ZERO_CAL_POWER               = -0.1;
        public static final double ZERO_CAL_TIMEOUT             = 10.0;     // in seconds
        public static final double STALL_MIN_POWER              = Math.abs(ZERO_CAL_POWER);
        public static final double STALL_TOLERANCE              = 0.5;      // in degrees
        public static final double STALL_TIMEOUT                = 0.25;     // in seconds
        public static final double STALL_RESET_TIMEOUT          = 0.0;

        // All drives with an absolute encoder: it reads one turn as 0 to 1, ABS_ENC_DEG_PER_ROTATION degrees.
        // ABS_ENC_ZERO_OFFSET is the reading at ABS_ENC_ZERO_POS degrees. The reading must not jump from 1 to 0 within
        // the travel: mount the encoder so that it reads about 0.5 in the middle of it. The SPARK MAX drives move the
        // jump to the zero offset, so there ABS_ENC_ZERO_POS must be outside of the travel.
        public static final boolean ABS_ENCODER_INVERTED        = false;
        public static final double ABS_ENC_ZERO_OFFSET          = IS_SPARK_MAX? 0.0: 0.5;
        public static final double ABS_ENC_ZERO_POS             = IS_SPARK_MAX? -180.0: 0.0;
        public static final double ABS_ENC_DEG_PER_ROTATION     = 360.0;
        // MotorAbsEncoder and CrServoAbsEncoder: CANCoder or Canandmag (the ID is the CAN ID), or AnalogEncoder (the ID
        // is the analog channel).
        public static final String ABS_ENCODER_NAME             = SUBSYSTEM_NAME + ".PanAbsEncoder";
        public static final EncoderType ABS_ENCODER_TYPE        =
            IS_CR_SERVO? EncoderType.AnalogEncoder: EncoderType.CANCoder;
        public static final int ABS_ENCODER_ID                  = ABS_ENCODER_TYPE == EncoderType.AnalogEncoder?
            RobotParams.HwConfig.AIN_PAN_ENCODER: RobotParams.HwConfig.CANID_PAN_ENCODER;

        // Turret geometry, in inches (x forward, y left): the turret center on the robot, and the camera on the
        // turret (CAMERA_ON_TURRET only) along the aim line, positive forward.
        public static final TrcPose2d shooterPoseOnRobot        = new TrcPose2d(-3.0, 0.0, 0.0);
        public static final TrcPose2d camPoseOnTurret           = new TrcPose2d(-2.75, 0.0, 0.0);
    }   //class PanMotorParams

    public static final class TiltMotorParams
    {
        // Second tilt motor driving the hood together with the first (it follows the first).
        private static final boolean HAS_TILT_FOLLOWER          = false;

        // TILT_DRIVE: a motor or a CR servo, which has no voltage compensation or brake mode (it runs from its own
        // regulated supply), and whose gains are in power units.
        private static final boolean IS_CR_SERVO                = TILT_DRIVE == PanTiltDrive.CrServoAbsEncoder;
        private static final boolean IS_SPARK_MAX               =
            TILT_DRIVE == PanTiltDrive.SparkMaxAbsEncoder || TILT_DRIVE == PanTiltDrive.SparkMaxSyncedEncoder;
        public static final MotorType MOTOR_TYPE                =
            IS_CR_SERVO? MotorType.CRServo: IS_SPARK_MAX? MotorType.CanSparkMax: MotorType.CanTalonFx;
        // CanSparkMax only: true for a brushless motor (e.g. NEO).
        public static final SparkMaxMotorParams SPARKMAX_PARAMS = new SparkMaxMotorParams(true);
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = !IS_CR_SERVO;
        public static final boolean MOTOR_BRAKE_ENABLED         = !IS_CR_SERVO;
        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".TiltMotor";
        // CAN ID of a motor or PWM channel of a CR servo.
        public static final int MOTOR_ID                        =
            IS_CR_SERVO? RobotParams.HwConfig.PWM_TILT_SERVO: RobotParams.HwConfig.CANID_TILT_MOTOR;
        // Set so positive power raises the hood (the angle increases).
        public static final boolean MOTOR_INVERTED              = false;
        // HAS_TILT_FOLLOWER only.
        public static final String FOLLOWER_NAME                = SUBSYSTEM_NAME + ".TiltFollower";
        public static final int FOLLOWER_ID                     =
            IS_CR_SERVO? RobotParams.HwConfig.PWM_TILT_FOLLOWER: RobotParams.HwConfig.CANID_TILT_FOLLOWER;
        public static final boolean FOLLOWER_INVERTED           = false;

        // Travel: POS_OFFSET is the angle at the lower hard stop (MotorEncoder zero calibration).
        // All the position values need to be determined for the subsystem and update posPresets accordingly.
        public static final double POS_OFFSET                   = 5.0;
        public static final double MIN_POS                      = 5.0;
        public static final double MAX_POS                      = 15.0;
        public static final double POS_PRESET_TOLERANCE         = 0.5;
        public static final double[] posPresets                 = {MIN_POS, 7.0, 9.0, 11.0, 13.0, MAX_POS};
        // Motion profile for position moves (USE_MOTION_PROFILE; off: plain PID with the power limit): maximum velocity
        // (deg/s), acceleration and deceleration (deg/s^2), in the positive direction, then in the negative one (NEG_).
        // Suspended while tracking a target. Characterization measures them (with headroom for the PID).
        private static final boolean USE_MOTION_PROFILE         = false;
        public static final double PROFILE_MAX_VEL              = 90.0;
        public static final double PROFILE_MAX_ACCEL            = 180.0;
        public static final double PROFILE_MAX_DECEL            = 180.0;
        public static final double PROFILE_NEG_MAX_VEL          = 90.0;
        public static final double PROFILE_NEG_MAX_ACCEL        = 180.0;
        public static final double PROFILE_NEG_MAX_DECEL        = 180.0;

        public static final double POWER_LIMIT                  = 0.5;

        // Position PID and feedforward: in volts, in power units for a CR servo.
        public static final double PID_TOLERANCE                = 0.5;      // in degrees
        // The PID control of the motor controller can't use MotorAbsEncoder or USE_MOTION_PROFILE.
        public static final boolean USE_SOFTWARE_PID            = true;
        public static final TrcMotor.PidParams motorPidParams   = new TrcMotor.PidParams()
            .setPidCoefficients(IS_CR_SERVO? 0.145: 1.45, 0.0, IS_CR_SERVO? 0.003: 0.007, 0.0, 0.0)
            .setFFCoefficients(IS_CR_SERVO? 0.0: 0.2, 0.0, 0.0)
            .setVoltageGainEnabled(!IS_CR_SERVO)
            .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID);

        // MotorEncoder, SparkMaxSyncedEncoder: motor encoder.
        public static final double GEAR_RATIO                   = 200.0;    // motor turns per hood turn
        public static final double DEG_PER_ROTATION             = 360.0/GEAR_RATIO;
        // MotorEncoder: zero calibration into the lower hard stop, and stall detection.
        public static final double ZERO_CAL_POWER               = -0.1;
        public static final double ZERO_CAL_TIMEOUT             = 5.0;      // in seconds
        public static final double STALL_MIN_POWER              = Math.abs(ZERO_CAL_POWER);
        public static final double STALL_TOLERANCE              = 0.2;      // in degrees
        public static final double STALL_TIMEOUT                = 0.25;     // in seconds
        public static final double STALL_RESET_TIMEOUT          = 0.0;

        // Turns of the absolute encoder per turn of the hood, 1.0 if it is on the axle of the hood.
        private static final double ABS_ENC_GEAR_RATIO          = 1.0;
        // All drives with an absolute encoder: it reads one turn as 0 to 1, ABS_ENC_DEG_PER_ROTATION degrees.
        // ABS_ENC_ZERO_OFFSET is the reading at ABS_ENC_ZERO_POS degrees. The reading must not jump from 1 to 0 within
        // the travel: mount the encoder so that it reads about 0.5 in the middle of it. The SPARK MAX drives move the
        // jump to the zero offset, so there ABS_ENC_ZERO_POS must be outside of the travel.
        public static final boolean ABS_ENCODER_INVERTED        = false;
        public static final double ABS_ENC_ZERO_OFFSET          = IS_SPARK_MAX? 0.0: 0.5;
        public static final double ABS_ENC_ZERO_POS             = IS_SPARK_MAX? 0.0: 0.0;
        public static final double ABS_ENC_DEG_PER_ROTATION     = 360.0/ABS_ENC_GEAR_RATIO;
        // MotorAbsEncoder and CrServoAbsEncoder: CANCoder or Canandmag (the ID is the CAN ID), or AnalogEncoder (the ID
        // is the analog channel).
        public static final String ABS_ENCODER_NAME             = SUBSYSTEM_NAME + ".TiltAbsEncoder";
        public static final EncoderType ABS_ENCODER_TYPE        =
            IS_CR_SERVO? EncoderType.AnalogEncoder: EncoderType.CANCoder;
        public static final int ABS_ENCODER_ID                  = ABS_ENCODER_TYPE == EncoderType.AnalogEncoder?
            RobotParams.HwConfig.AIN_TILT_ENCODER: RobotParams.HwConfig.CANID_TILT_ENCODER;
    }   //class TiltMotorParams

    public static final class FeederParams
    {
        // Feeder Motor.
        // CanTalonFx, CanSparkMax etc.
        public static final MotorType MOTOR_TYPE                = MotorType.CanTalonFx;
        // CanSparkMax only: true for a brushless motor (e.g. NEO).
        public static final SparkMaxMotorParams SPARKMAX_PARAMS = new SparkMaxMotorParams(true);
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_ENABLED         = true;
        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".TransferMotor";
        public static final int MOTOR_ID                        = RobotParams.HwConfig.CANID_FEEDER_MOTOR;
        public static final boolean MOTOR_INVERTED              = false;
        public static final double TRANSFER_POWER               = 1.0;

        // Feeder ServoGate: servo positions (0 to 1).
        public static final String SERVO_NAME                   = SUBSYSTEM_NAME + ".GateServo";
        public static final int SERVO_CHANNEL                   = RobotParams.HwConfig.PWM_GATE_SERVO;
        public static final boolean SERVO_INVERTED              = false;
        public static final double GATE_OPEN_POS                = 0.6;
        public static final double GATE_CLOSED_POS              = 0.2;
    }   //class FeederParams

    public static final class TargetParams
    {
        // Odometry aiming: the target's field position for the red alliance, in inches (see RobotParams.Game). Robot
        // converts it for blue.
        public static final TrcPose2d RED_TARGET_POSE           = new TrcPose2d(-310.0, -60.0, 0.0);
        // Vision aiming: the AprilTag on the target for each alliance.
        public static final int BLUE_TARGET_APRILTAG_ID         = 20;
        public static final int RED_TARGET_APRILTAG_ID          = 24;
        // Default target tracking: track the flywheel too (spin it up while aiming), not only pan and tilt.
        public static final boolean TRACK_FLYWHEEL_DEFAULT      = true;
    }   //class TargetParams

    /**
     * This class contains the parameters of a manual shot: it doesn't use target tracking, the shooter is aimed at
     * fixed values (e.g. a known spot on the field).
     */
    public static final class ManualShootParams
    {
        public final Double flywheelRpm;
        public final Double tiltAngle;
        public final Double panAngle;
        public final int elementsToShoot;
        public final double timeout;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param flywheelRpm specifies the flywheel RPM, null for the gamepad-adjusted velocity (shootMotorVelocity).
         * @param tiltAngle specifies the tilt angle, null to leave the hood where it is.
         * @param panAngle specifies the pan angle, null to leave the turret where it is.
         * @param elementsToShoot specifies the number of elements to shoot.
         * @param timeout specifies the shoot timeout in seconds.
         */
        public ManualShootParams(
            Double flywheelRpm, Double tiltAngle, Double panAngle, int elementsToShoot, double timeout)
        {
            this.flywheelRpm = flywheelRpm;
            this.tiltAngle = tiltAngle;
            this.panAngle = panAngle;
            this.elementsToShoot = elementsToShoot;
            this.timeout = timeout;
        }   //ManualShootParams

        /**
         * This method returns the parameters in string form.
         *
         * @return parameters in string form.
         */
        @Override
        public String toString()
        {
            return "flywheelRpm=" + flywheelRpm + ", tilt=" + tiltAngle + ", pan=" + panAngle +
                   ", elementsToShoot=" + elementsToShoot + ", timeout=" + timeout;
        }   //toString

    }   //class ManualShootParams

    // Manual shot with the gamepad-adjusted flywheel velocity, the hood and turret where they are.
    public static final ManualShootParams defaultManualShootParams = new ManualShootParams(null, null, null, 3, 5.0);

    private static final TrcLookupTable.Region region =
        new TrcLookupTable.Region(0.0, new double[][] {null, null, null});
    // Shoot table: by target distance (inches from the turret center), the flywheel RPM, tilt angle and time of
    // flight. Tune it with FrcTest "Tune Shoot Table". The values below are samples.
    public static final TrcLookupTable shootParamsTable = new TrcLookupTable()
        //        name,     distance,   region,     flywheelRpm, tiltAngle, tof
        .addEntry(null,     24.0,       region,     2150.0,      5.0,       1.0)
        .addEntry(null,     36.0,       region,     2250.0,      8.0,       1.0)
        .addEntry(null,     48.0,       region,     2350.0,      12.0,      1.0)
        .addEntry(null,     60.0,       region,     2450.0,      14.0,      1.0)
        .addEntry(null,     72.0,       region,     2550.0,      15.0,      1.0);

    private final Robot robot;
    private final TrcShooter shooter;
    private final TrcShooterAimer aimer;
    // Feeder: the transfer motor (Motor) or the gate servo (ServoGate), null if none.
    private final TrcMotor transfer;
    private final TrcServo gate;
    private final TrcShootSequencer shootSequencer;
    // Flywheel velocity for manual shoot and tuning, adjustable with the gamepad.
    public final TrcDiscreteValue shootMotorVelocity;
    // The pan angle can be trusted (MotorEncoder: after zero calibration; an analog absolute encoder: once it has given
    // a valid reading). Without a pan there is no turret angle to distrust.
    private volatile boolean panAngleValid =
        !HAS_PAN || PAN_DRIVE != PanTiltDrive.MotorEncoder && !isPanEncoderAnalog();
    // CAMERA_ON_TURRET only: the recent pan angles.
    private final TimeInterpolatableBuffer<Double> panAngleHistory =
        TimeInterpolatableBuffer.createDoubleBuffer(PAN_HISTORY_TIME);
    private final FrcChoiceMenu<TrcLookupTable.Interpolation> interpolationMenu;
    // Last powers sent by each analog action.
    private final double[] prevMovePowers = new double[2];
    private final double[] prevManualPowers = new double[2];
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    private final TrcDataLog.DoubleEntry flywheelRpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheel/rpm", "rpm");
    private final TrcDataLog.DoubleEntry flywheelTargetRpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheel/targetRpm", "rpm");
    private final TrcDataLog.DoubleEntry flywheelPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheel/power", null);
    private final TrcDataLog.DoubleEntry flywheelCurrentEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheel/current", "A");
    private final TrcDataLog.DoubleEntry flywheel2RpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheel2/rpm", "rpm");
    private final TrcDataLog.DoubleEntry flywheel2TargetRpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheel2/targetRpm", "rpm");
    private final TrcDataLog.DoubleEntry panAngleEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pan/angle", "deg");
    private final TrcDataLog.DoubleEntry panTargetEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pan/target", "deg");
    private final TrcDataLog.DoubleEntry panPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pan/power", null);
    private final TrcDataLog.DoubleEntry tiltAngleEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tilt/angle", "deg");
    private final TrcDataLog.DoubleEntry tiltTargetEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tilt/target", "deg");
    private final TrcDataLog.DoubleEntry tiltPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tilt/power", null);
    private final TrcDataLog.DoubleEntry feederEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/feeder", null);
    private final TrcDataLog.DoubleEntry elementsEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/elementsLeft", null);

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object to access other subsystems if necessary.
     */
    public Shooter(Robot robot)
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL, ButtonAction.class, AnalogAction.class);

        this.robot = robot;
        interpolationMenu = new FrcChoiceMenu<>(DBKEY_INTERPOLATION);
        interpolationMenu.addChoice(
            "Linear", TrcLookupTable.Interpolation.LinearInterpolation, true, false);
        interpolationMenu.addChoice(
            "Polynomial", TrcLookupTable.Interpolation.PolynomialRegression, false, true);

        shooter = new TrcShooter(
            SUBSYSTEM_NAME, createShootMotor1(), hasIndependentShootMotor2()? createShootMotor2(): null,
            HAS_TILT? createTiltMotor(): null,
            new TrcShooter.PanTiltParams(
                TiltMotorParams.POWER_LIMIT, TiltMotorParams.MIN_POS, TiltMotorParams.MAX_POS),
            HAS_PAN? createPanMotor(): null,
            new TrcShooter.PanTiltParams(PanMotorParams.POWER_LIMIT, PanMotorParams.MIN_POS, PanMotorParams.MAX_POS));
        shootMotorVelocity = new TrcDiscreteValue(
            SUBSYSTEM_NAME + ".motorTargetVel",
            ShootMotorParams.MIN_VEL, ShootMotorParams.MAX_VEL, ShootMotorParams.MIN_VEL_INC,
            ShootMotorParams.MAX_VEL_INC, ShootMotorParams.DEF_VEL, ShootMotorParams.DEF_VEL_INC);
        aimer = createAimer();

        transfer = FEEDER == Feeder.Motor? createTransfer(): null;
        gate = FEEDER == Feeder.ServoGate? createGate(): null;
        shootSequencer = FEEDER == Feeder.None? null: createShootSequencer();

        // Characterization: the flywheels (velocity), and the pan and tilt (position). A CR servo's power is a speed
        // command, not a voltage: power model.
        addCharacterization(
            ShootMotorParams.MOTOR1_NAME, shooter.getShootMotor1(), CmdMechanismCharacterization.Params.forVelocity());
        if (shooter.getShootMotor2() != null)
        {
            addCharacterization(
                ShootMotorParams.MOTOR2_NAME, shooter.getShootMotor2(),
                CmdMechanismCharacterization.Params.forVelocity());
        }

        if (HAS_PAN)
        {
            addCharacterization(
                PanMotorParams.MOTOR_NAME, shooter.getPanMotor(),
                CmdMechanismCharacterization.Params.forPosition(PanMotorParams.MIN_POS, PanMotorParams.MAX_POS)
                    .setPowerModel(PanMotorParams.IS_CR_SERVO)
                    .setMaxPower(PanMotorParams.POWER_LIMIT));
        }

        if (HAS_TILT)
        {
            addCharacterization(
                TiltMotorParams.MOTOR_NAME, shooter.getTiltMotor(),
                CmdMechanismCharacterization.Params.forPosition(TiltMotorParams.MIN_POS, TiltMotorParams.MAX_POS)
                    .setPowerModel(TiltMotorParams.IS_CR_SERVO)
                    .setMaxPower(TiltMotorParams.POWER_LIMIT));
        }
    }   //Shooter

    /**
     * This method creates flywheel motor 1, with motor 2 if that follows it: velocity in revolutions per second, and
     * the velocity PID.
     *
     * @return created motor.
     */
    private static TrcMotor createShootMotor1()
    {
        FrcMotorActuator.Params motorParams = new FrcMotorActuator.Params()
            .setPrimaryMotor(
                ShootMotorParams.MOTOR1_NAME, ShootMotorParams.MOTOR_TYPE, ShootMotorParams.MOTOR1_INVERTED,
                ShootMotorParams.MOTOR_VOLTCOMP_ENABLED, ShootMotorParams.MOTOR_BRAKE_ENABLED,
                ShootMotorParams.MOTOR1_ID, null, ShootMotorParams.SPARKMAX_PARAMS)
            .setPositionScaleAndOffset(ShootMotorParams.REV_PER_ROTATION, 0.0);

        if (ShootMotorParams.HAS_TWO_SHOOT_MOTORS && ShootMotorParams.SHOOT_MOTOR2_IS_FOLLOWER)
        {
            motorParams.addFollowerMotor(
                ShootMotorParams.MOTOR2_NAME, ShootMotorParams.MOTOR_TYPE, ShootMotorParams.MOTOR2_INVERTED,
                ShootMotorParams.MOTOR_VOLTCOMP_ENABLED, ShootMotorParams.MOTOR_BRAKE_ENABLED,
                ShootMotorParams.MOTOR2_ID, null, ShootMotorParams.SPARKMAX_PARAMS);
        }

        TrcMotor motor = new FrcMotorActuator(motorParams).getMotor();
        motor.setVelocityPidParameters(ShootMotorParams.motorPidParams, null);

        return motor;
    }   //createShootMotor1

    /**
     * This method creates flywheel motor 2 if it is independent.
     *
     * @return created motor.
     */
    private static TrcMotor createShootMotor2()
    {
        TrcMotor motor = new FrcMotorActuator(
            new FrcMotorActuator.Params()
                .setPrimaryMotor(
                    ShootMotorParams.MOTOR2_NAME, ShootMotorParams.MOTOR_TYPE, ShootMotorParams.MOTOR2_INVERTED,
                    ShootMotorParams.MOTOR_VOLTCOMP_ENABLED, ShootMotorParams.MOTOR_BRAKE_ENABLED,
                    ShootMotorParams.MOTOR2_ID, null, ShootMotorParams.SPARKMAX_PARAMS)
                .setPositionScaleAndOffset(ShootMotorParams.REV_PER_ROTATION, 0.0)).getMotor();
        motor.setVelocityPidParameters(ShootMotorParams.motor2PidParams, null);

        return motor;
    }   //createShootMotor2

    /**
     * This method creates the pan motor: the encoder that measures the angle (PAN_DRIVE), the PID and the soft limits.
     *
     * @return created motor.
     */
    private static TrcMotor createPanMotor()
    {
        FrcMotorActuator.Params motorParams = new FrcMotorActuator.Params()
            .setPrimaryMotor(
                PanMotorParams.MOTOR_NAME, PanMotorParams.MOTOR_TYPE, PanMotorParams.MOTOR_INVERTED,
                PanMotorParams.MOTOR_VOLTCOMP_ENABLED, PanMotorParams.MOTOR_BRAKE_ENABLED, PanMotorParams.MOTOR_ID,
                null, PanMotorParams.SPARKMAX_PARAMS)
            .setPositionPresets(PanMotorParams.POS_PRESET_TOLERANCE, PanMotorParams.posPresets);

        switch (PAN_DRIVE)
        {
            case MotorEncoder:
                // The angle is relative to the zero calibration hard stop (POS_OFFSET).
                motorParams.setPositionScaleAndOffset(PanMotorParams.DEG_PER_ROTATION, PanMotorParams.POS_OFFSET);
                break;

            case MotorAbsEncoder:
            case CrServoAbsEncoder:
                motorParams
                    .setExternalEncoder(
                        PanMotorParams.ABS_ENCODER_NAME, PanMotorParams.ABS_ENCODER_TYPE,
                        PanMotorParams.ABS_ENCODER_INVERTED, PanMotorParams.ABS_ENCODER_ID, null, false)
                    .setPositionScaleAndOffset(
                        PanMotorParams.ABS_ENC_DEG_PER_ROTATION, PanMotorParams.ABS_ENC_ZERO_POS,
                        PanMotorParams.ABS_ENC_ZERO_OFFSET);
                break;

            case SparkMaxAbsEncoder:
                motorParams
                    .setMotorAbsoluteEncoder(PanMotorParams.ABS_ENCODER_INVERTED, PanMotorParams.ABS_ENC_ZERO_OFFSET)
                    .setPositionScaleAndOffset(
                        PanMotorParams.ABS_ENC_DEG_PER_ROTATION, PanMotorParams.ABS_ENC_ZERO_POS);
                break;

            case SparkMaxSyncedEncoder:
                motorParams
                    .setMotorAbsoluteEncoderSync(
                        PanMotorParams.ABS_ENCODER_INVERTED, PanMotorParams.ABS_ENC_ZERO_OFFSET,
                        PanMotorParams.ABS_ENC_DEG_PER_ROTATION, PanMotorParams.ABS_ENC_ZERO_POS)
                    .setPositionScaleAndOffset(PanMotorParams.DEG_PER_ROTATION, 0.0);
                break;
        }

        if (PanMotorParams.HAS_PAN_FOLLOWER)
        {
            motorParams.addFollowerMotor(
                PanMotorParams.FOLLOWER_NAME, PanMotorParams.MOTOR_TYPE, PanMotorParams.FOLLOWER_INVERTED,
                PanMotorParams.MOTOR_VOLTCOMP_ENABLED, PanMotorParams.MOTOR_BRAKE_ENABLED, PanMotorParams.FOLLOWER_ID,
                null, PanMotorParams.SPARKMAX_PARAMS);
        }

        TrcMotor motor = new FrcMotorActuator(motorParams).getMotor();
        motor.setPositionPidParameters(PanMotorParams.motorPidParams, null);
        if (PanMotorParams.USE_MOTION_PROFILE)
        {
            motor.enableMotionProfile(
                new TrcTrapezoidProfile(
                    PanMotorParams.PROFILE_MAX_VEL, PanMotorParams.PROFILE_MAX_ACCEL, PanMotorParams.PROFILE_MAX_DECEL)
                    .setNegativeDirectionLimits(
                        PanMotorParams.PROFILE_NEG_MAX_VEL, PanMotorParams.PROFILE_NEG_MAX_ACCEL,
                        PanMotorParams.PROFILE_NEG_MAX_DECEL));
        }

        if (PAN_DRIVE == PanTiltDrive.MotorEncoder)
        {
            // Zero calibration stalls the motor against the hard stop: stall protection detects that.
            motor.setStallProtection(
                PanMotorParams.STALL_MIN_POWER, PanMotorParams.STALL_TOLERANCE, PanMotorParams.STALL_TIMEOUT,
                PanMotorParams.STALL_RESET_TIMEOUT);
        }
        motor.setSoftPositionLimits(PanMotorParams.MIN_POS, PanMotorParams.MAX_POS, false);

        return motor;
    }   //createPanMotor

    /**
     * This method creates the tilt motor: the encoder that measures the angle (TILT_DRIVE), the PID and the soft
     * limits.
     *
     * @return created motor.
     */
    private static TrcMotor createTiltMotor()
    {
        FrcMotorActuator.Params motorParams = new FrcMotorActuator.Params()
            .setPrimaryMotor(
                TiltMotorParams.MOTOR_NAME, TiltMotorParams.MOTOR_TYPE, TiltMotorParams.MOTOR_INVERTED,
                TiltMotorParams.MOTOR_VOLTCOMP_ENABLED, TiltMotorParams.MOTOR_BRAKE_ENABLED, TiltMotorParams.MOTOR_ID,
                null, TiltMotorParams.SPARKMAX_PARAMS)
            .setPositionPresets(TiltMotorParams.POS_PRESET_TOLERANCE, TiltMotorParams.posPresets);

        switch (TILT_DRIVE)
        {
            case MotorEncoder:
                // The angle is relative to the zero calibration hard stop (POS_OFFSET).
                motorParams.setPositionScaleAndOffset(TiltMotorParams.DEG_PER_ROTATION, TiltMotorParams.POS_OFFSET);
                break;

            case MotorAbsEncoder:
            case CrServoAbsEncoder:
                motorParams
                    .setExternalEncoder(
                        TiltMotorParams.ABS_ENCODER_NAME, TiltMotorParams.ABS_ENCODER_TYPE,
                        TiltMotorParams.ABS_ENCODER_INVERTED, TiltMotorParams.ABS_ENCODER_ID, null, false)
                    .setPositionScaleAndOffset(
                        TiltMotorParams.ABS_ENC_DEG_PER_ROTATION, TiltMotorParams.ABS_ENC_ZERO_POS,
                        TiltMotorParams.ABS_ENC_ZERO_OFFSET);
                break;

            case SparkMaxAbsEncoder:
                motorParams
                    .setMotorAbsoluteEncoder(TiltMotorParams.ABS_ENCODER_INVERTED, TiltMotorParams.ABS_ENC_ZERO_OFFSET)
                    .setPositionScaleAndOffset(
                        TiltMotorParams.ABS_ENC_DEG_PER_ROTATION, TiltMotorParams.ABS_ENC_ZERO_POS);
                break;

            case SparkMaxSyncedEncoder:
                motorParams
                    .setMotorAbsoluteEncoderSync(
                        TiltMotorParams.ABS_ENCODER_INVERTED, TiltMotorParams.ABS_ENC_ZERO_OFFSET,
                        TiltMotorParams.ABS_ENC_DEG_PER_ROTATION, TiltMotorParams.ABS_ENC_ZERO_POS)
                    .setPositionScaleAndOffset(TiltMotorParams.DEG_PER_ROTATION, 0.0);
                break;
        }

        if (TiltMotorParams.HAS_TILT_FOLLOWER)
        {
            motorParams.addFollowerMotor(
                TiltMotorParams.FOLLOWER_NAME, TiltMotorParams.MOTOR_TYPE, TiltMotorParams.FOLLOWER_INVERTED,
                TiltMotorParams.MOTOR_VOLTCOMP_ENABLED, TiltMotorParams.MOTOR_BRAKE_ENABLED,
                TiltMotorParams.FOLLOWER_ID,
                null, TiltMotorParams.SPARKMAX_PARAMS);
        }

        TrcMotor motor = new FrcMotorActuator(motorParams).getMotor();
        motor.setPositionPidParameters(TiltMotorParams.motorPidParams, null);
        if (TiltMotorParams.USE_MOTION_PROFILE)
        {
            motor.enableMotionProfile(
                new TrcTrapezoidProfile(
                    TiltMotorParams.PROFILE_MAX_VEL, TiltMotorParams.PROFILE_MAX_ACCEL,
                    TiltMotorParams.PROFILE_MAX_DECEL)
                    .setNegativeDirectionLimits(
                        TiltMotorParams.PROFILE_NEG_MAX_VEL, TiltMotorParams.PROFILE_NEG_MAX_ACCEL,
                        TiltMotorParams.PROFILE_NEG_MAX_DECEL));
        }

        if (TILT_DRIVE == PanTiltDrive.MotorEncoder)
        {
            // Zero calibration stalls the motor against the hard stop: stall protection detects that.
            motor.setStallProtection(
                TiltMotorParams.STALL_MIN_POWER, TiltMotorParams.STALL_TOLERANCE, TiltMotorParams.STALL_TIMEOUT,
                TiltMotorParams.STALL_RESET_TIMEOUT);
        }
        motor.setSoftPositionLimits(TiltMotorParams.MIN_POS, TiltMotorParams.MAX_POS, false);

        return motor;
    }   //createTiltMotor

    /**
     * This method creates the aimer: where the target is (odometry and/or vision), the shoot table, shooting on the
     * move, and the turret geometry.
     *
     * @return created aimer.
     */
    private TrcShooterAimer createAimer()
    {
        TrcShooterAimer.Params aimerParams = new TrcShooterAimer.Params()
            .setShooterPoseOnRobot(PanMotorParams.shooterPoseOnRobot)
            .setShootTable(shootParamsTable, interpolationMenu::getCurrentChoiceObject)
            .setPanAngleValid(this::isPanAngleValid);

        if (CAMERA_ON_TURRET)
        {
            aimerParams.setCameraPoseOnTurret(PanMotorParams.camPoseOnTurret);
        }

        if (robot.vision != null)
        {
            // Aim by vision when selected on the Dashboard and the target AprilTag is seen.
            aimerParams.setVisionTarget(this::getTargetVisionSample, this::isAimByVision);
        }

        if (robot.robotBase != null)
        {
            // Odometry aiming and shooting on the move need the drive base.
            aimerParams
                .setOdometryTarget(() -> robot.robotBase.driveBase.getFieldPosition(), this::getTargetFieldPose)
                .setSotm(
                    () -> dashboard.getBoolean(DBKEY_USE_SOTM, DefaultSettings.USE_SOTM), robot.robotBase.driveBase,
                    ShootMotorParams.EXIT_DELAY);
        }

        return new TrcShooterAimer(SUBSYSTEM_NAME + ".aimer", shooter, aimerParams);
    }   //createAimer

    /**
     * This method creates the transfer motor (FEEDER Motor).
     *
     * @return transfer motor.
     */
    private TrcMotor createTransfer()
    {
        return new FrcMotorActuator(
            new FrcMotorActuator.Params().setPrimaryMotor(
                FeederParams.MOTOR_NAME, FeederParams.MOTOR_TYPE, FeederParams.MOTOR_INVERTED,
                FeederParams.MOTOR_VOLTCOMP_ENABLED, FeederParams.MOTOR_BRAKE_ENABLED, FeederParams.MOTOR_ID, null,
                FeederParams.SPARKMAX_PARAMS)).getMotor();
    }   //createTransfer

    /**
     * This method creates the gate servo (FEEDER ServoGate), closed.
     *
     * @return gate servo.
     */
    private TrcServo createGate()
    {
        TrcServo servo = new FrcServoActuator(
            new FrcServoActuator.Params().setPrimaryServo(
                FeederParams.SERVO_NAME, FeederParams.SERVO_CHANNEL, FeederParams.SERVO_INVERTED)).getServo();
        servo.setPosition(FeederParams.GATE_CLOSED_POS);

        return servo;
    }   //createGate

    /**
     * This method creates the shoot sequencer: the feeder pushes the elements into the flywheel, the loader (the
     * intake) brings the next one up, and each shot is detected from the flywheel dip.
     *
     * @return shoot sequencer.
     */
    private TrcShootSequencer createShootSequencer()
    {
        TrcShootSequencer.Stage feederStage =
            transfer != null?
                TrcShootSequencer.motorStage(transfer):
                TrcShootSequencer.servoGateStage(gate, FeederParams.GATE_OPEN_POS, FeederParams.GATE_CLOSED_POS);
        TrcShootSequencer.Stage loaderStage =
            HAS_LOADER && robot.intake != null?
                TrcShootSequencer.powerStage(robot.intake::setPower, robot.intake::cancel, robot.intake::getPower):
                null;
        // A gate can't reverse, so it doesn't unjam.
        double unjamDelay = transfer != null? ShootMotorParams.METERED_FEED_UNJAM_DELAY: 0.0;
        TrcShootSequencer.Params seqParams = new TrcShootSequencer.Params()
            .setShotDetection(
                ShootMotorParams.VEL_TRIGGER_THRESHOLD, ShootMotorParams.VEL_RECOVER_TOLERANCE,
                ShootMotorParams.VEL_TRIGGER_SETTLING)
            .setFeedSpeeds(
                FeederParams.TRANSFER_POWER, ShootMotorParams.METERED_FIRST_FEED_POWER,
                ShootMotorParams.METERED_FEED_POWER)
            .setFeedGate(ShootMotorParams.METERED_FEED_RPM_TOLERANCE, ShootMotorParams.METERED_FEED_GATE_MAX_WAIT)
            .setJamHandling(
                ShootMotorParams.METERED_FEED_ASSIST_DELAY, unjamDelay, ShootMotorParams.METERED_UNJAM_TIME,
                ShootMotorParams.METERED_FIRST_FEED_TIMEOUT, ShootMotorParams.METERED_FEED_TIMEOUT)
            .setDoubleShotDetection(ShootMotorParams.DOUBLE_DIP_RISE, ShootMotorParams.DOUBLE_DIP_DROP)
            .setBangBangRecovery(
                () -> dashboard.getBoolean(DBKEY_USE_BANG_BANG, DefaultSettings.USE_BANG_BANG),
                ShootMotorParams.BANGBANG_LOW_POWER,
                ShootMotorParams.BANGBANG_HIGH_POWER, ShootMotorParams.BANGBANG_EXIT_ERROR);

        if (loaderStage != null)
        {
            seqParams.setLoader(
                Intake.Params.INTAKE_POWER, -Intake.Params.EJECT_POWER, ShootMotorParams.METERED_FIRST_LOAD_TIME,
                ShootMotorParams.METERED_LOAD_TIME, ShootMotorParams.METERED_FEED_LOADER_OVERLAP);
        }

        return new TrcShootSequencer(
            SUBSYSTEM_NAME + ".shootSequencer", shooter, feederStage, loaderStage, seqParams);
    }   //createShootSequencer

    /**
     * This method returns the created shooter.
     *
     * @return created shooter.
     */
    public TrcShooter getShooter()
    {
        return shooter;
    }   //getShooter

    /**
     * This method returns the shooter aimer, which also provides the turret camera geometry.
     *
     * @return shooter aimer.
     */
    public TrcShooterAimer getAimer()
    {
        return aimer;
    }   //getAimer

    /**
     * This method checks if the absolute encoder of the pan is an analog one, which reads 0 without power.
     *
     * @return true if it is, false otherwise.
     */
    private static boolean isPanEncoderAnalog()
    {
        return (PAN_DRIVE == PanTiltDrive.MotorAbsEncoder || PAN_DRIVE == PanTiltDrive.CrServoAbsEncoder) &&
               PanMotorParams.ABS_ENCODER_TYPE == EncoderType.AnalogEncoder;
    }   //isPanEncoderAnalog

    /**
     * This method checks if the pan angle can be trusted, e.g. for vision localization or position control. Without a
     * pan, there is no turret angle to distrust.
     *
     * @return true if the pan angle is valid, false otherwise.
     */
    public boolean isPanAngleValid()
    {
        TrcMotor panMotor = shooter.getPanMotor();

        if (!panAngleValid && isPanEncoderAnalog())
        {
            panAngleValid = panMotor.getEncoderRawPosition() >= ABS_ENC_MIN_VALID_READING;
        }

        return panMotor == null || panAngleValid && !panMotor.isCalibrating();
    }   //isPanAngleValid

    /**
     * This method records the pan angle for getTurretCameraPose (CAMERA_ON_TURRET). It must be called periodically on
     * the main robot thread.
     */
    public void recordPanAngle()
    {
        if (CAMERA_ON_TURRET && shooter.getPanMotor() != null)
        {
            panAngleHistory.addSample(TrcTimer.getCurrentTime(), shooter.getPanMotor().getPosition());
        }
    }   //recordPanAngle

    /**
     * This method returns where the camera on the turret was at the given time in the recent past (CAMERA_ON_TURRET).
     *
     * @param timestamp specifies the time in seconds.
     * @return camera pose relative to the robot center.
     */
    public TrcPose2d getTurretCameraPose(double timestamp)
    {
        double panAngle = panAngleHistory.getSample(timestamp).orElse(0.0);

        return aimer.getRobotToCamPose(panAngle);
    }   //getTurretCameraPose

    /**
     * This method checks if the Dashboard selects to aim by vision, otherwise by odometry.
     *
     * @return true to aim by vision, false to aim by odometry.
     */
    public boolean isAimByVision()
    {
        return dashboard.getBoolean(DBKEY_AIM_BY_VISION, DefaultSettings.AIM_BY_VISION);
    }   //isAimByVision

    /**
     * This method returns the target's field position for the alliance (odometry aiming).
     *
     * @return target field position.
     */
    private TrcPose2d getTargetFieldPose()
    {
        return robot.adjustPoseByAlliance(FrcAuto.autoChoices.alliance, TargetParams.RED_TARGET_POSE);
    }   //getTargetFieldPose

    /**
     * This method is called by the aimer to get the vision detection of the target (its AprilTag for the alliance).
     *
     * @return vision detection of the target, null if not detected.
     */
    private TrcShooterAimer.VisionSample getTargetVisionSample()
    {
        TrcShooterAimer.VisionSample visionSample = null;

        if (robot.vision != null)
        {
            TrcVision.TargetInfo targetInfo = robot.vision.getBestDetectedAprilTag(
                null,
                FrcAuto.autoChoices.alliance == Alliance.RED?
                    TargetParams.RED_TARGET_APRILTAG_ID: TargetParams.BLUE_TARGET_APRILTAG_ID);
            if (targetInfo != null)
            {
                visionSample = new TrcShooterAimer.VisionSample(targetInfo.getTargetPose(), targetInfo.getFrameAge());
            }
        }

        return visionSample;
    }   //getTargetVisionSample

    //
    // Target Tracking.
    //

    /**
     * This method enables Target Tracking: the turret, hood and optionally the flywheel follow the aimer.
     *
     * @param trackFlywheel specifies true to track flywheel velocity, false if not.
     * @param trackTilt specifies true to track tilt position, false if not.
     * @param trackPan specifies true to track pan position, false if not.
     */
    public void enableTargetTracking(boolean trackFlywheel, boolean trackTilt, boolean trackPan)
    {
        shooter.enableTargetTracking(new TrcShooter.TargetTrackingParams(trackFlywheel, trackTilt, trackPan), aimer);
    }   //enableTargetTracking

    /**
     * This method disables Target Tracking.
     */
    public void disableTargetTracking()
    {
        shooter.disableTargetTracking();
    }   //disableTargetTracking

    /**
     * This method checks if Target Tracking is enabled.
     *
     * @return true if Target Tracking is enabled, false if disabled.
     */
    public boolean isTargetTrackingEnabled()
    {
        return shooter.isTargetTrackingEnabled();
    }   //isTargetTrackingEnabled

    //
    // Shooting.
    //

    /**
     * This method creates a shoot request with the feed mode chosen on the Dashboard (metered or continuous).
     *
     * @param elementsToShoot specifies the number of elements to shoot.
     * @param timeout specifies the timeout of the whole shoot in seconds, 0 for no timeout.
     * @return shoot request.
     */
    public TrcShootSequencer.ShootRequest createShootRequest(int elementsToShoot, double timeout)
    {
        return new TrcShootSequencer.ShootRequest(
            elementsToShoot, timeout,
            dashboard.getBoolean(DBKEY_USE_METERED_FEED, DefaultSettings.USE_METERED_FEED)?
                TrcShootSequencer.FeedMode.Metered: TrcShootSequencer.FeedMode.Continuous);
    }   //createShootRequest

    /**
     * This method feeds the elements into the shooter, typically called by TrcShooter.aimShooter when the flywheel is
     * up to speed and the turret and hood are on target (TrcShooter.ShootOperation).
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     * @param completionEvent specifies the event to signal when shooting is done, can be null.
     * @param context specifies the ShootRequest, null for the default (3 elements, 5 seconds).
     */
    public void shoot(String owner, TrcEvent completionEvent, Object context)
    {
        TrcShootSequencer.ShootRequest request =
            context != null? (TrcShootSequencer.ShootRequest) context: createShootRequest(3, 5.0);

        if (shootSequencer != null)
        {
            shootSequencer.shoot(owner, completionEvent, request);
        }
        else if (completionEvent != null)
        {
            shooter.tracer.traceInfo(instanceName, "There is no feeder, signal completion anyway.");
            completionEvent.signal();
        }
    }   //shoot

    /**
     * This method cancels the shoot sequence in progress if any. It does not change Target Tracking.
     */
    public void cancelShootAction()
    {
        if (shootSequencer != null)
        {
            shootSequencer.cancel();
        }
    }   //cancelShootAction

    /**
     * This method stops the feeder: the transfer motor stops, the gate closes.
     */
    public void stopFeeder()
    {
        if (transfer != null)
        {
            transfer.cancel();
        }
        else if (gate != null)
        {
            gate.setPosition(FeederParams.GATE_CLOSED_POS);
        }
    }   //stopFeeder

    /**
     * This method starts a manual shot: target tracking is off for the shot (and restored after it), the shooter aims
     * at the fixed values, then shoots, and turns the flywheel off OFF_DELAY after it (unless the restored tracking
     * tracks the flywheel). The turret, when given an angle, is locked by its PID and not waited on, so a misbehaving
     * turret can't block the shot.
     *
     * @param manualShootParams specifies the manual shoot parameters.
     */
    public void startManualShoot(ManualShootParams manualShootParams)
    {
        final TrcShooter.TargetTrackingParams savedTrackingParams = shooter.getTargetTrackingParams();
        double flywheelRpm =
            manualShootParams.flywheelRpm != null? manualShootParams.flywheelRpm: shootMotorVelocity.getValue();
        TrcEvent shootDoneEvent = new TrcEvent(instanceName + ".shootDone");
        Double shootOffDelay =
            savedTrackingParams != null && savedTrackingParams.trackFlywheelVel? null: ShootMotorParams.OFF_DELAY;

        // Make sure target tracking isn't fighting us for the shooter; restore it when the shot is done.
        if (isTargetTrackingEnabled())
        {
            disableTargetTracking();
        }
        shootDoneEvent.setCallback(
            (ctxt, canceled) ->
            {
                if (savedTrackingParams != null)
                {
                    shooter.enableTargetTracking(savedTrackingParams, aimer);
                }
            },
            null);
        shooter.aimShooter(
            instanceName, flywheelRpm, getFlywheel2Rpm(flywheelRpm), null, manualShootParams.tiltAngle,
            shootDoneEvent, 0.0, this::shoot,
            createShootRequest(manualShootParams.elementsToShoot, manualShootParams.timeout), shootOffDelay);
        if (manualShootParams.panAngle != null)
        {
            if (isPanAngleValid())
            {
                shooter.setPanAngle(instanceName, manualShootParams.panAngle);
            }
            else
            {
                shooter.tracer.traceWarn(instanceName, "Pan angle not valid, turret not locked.");
            }
        }
        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Shoot (" + manualShootParams + ")");
    }   //startManualShoot

    /**
     * This method cancels a manual shot: it cancels the shooter and the feed sequence and stops the feeder.
     */
    public void cancelManualShoot()
    {
        shooter.cancel(instanceName);
        cancelShootAction();
        stopFeeder();
    }   //cancelManualShoot

    /**
     * This method checks if the shooter has a second flywheel motor that runs at its own RPM (not a follower).
     *
     * @return true if motor 2 is independent, false if it is a follower or there is none.
     */
    public static boolean hasIndependentShootMotor2()
    {
        return ShootMotorParams.HAS_TWO_SHOOT_MOTORS && !ShootMotorParams.SHOOT_MOTOR2_IS_FOLLOWER;
    }   //hasIndependentShootMotor2

    /**
     * This method returns the flywheel 2 RPM for a flywheel 1 RPM: an independent motor 2 runs at MOTOR2_RPM_RATIO of
     * it, a follower (or none) gets null.
     *
     * @param flywheel1Rpm specifies the flywheel 1 RPM.
     * @return flywheel 2 RPM, null if motor 2 is not independent.
     */
    private static Double getFlywheel2Rpm(double flywheel1Rpm)
    {
        return hasIndependentShootMotor2()? flywheel1Rpm*ShootMotorParams.MOTOR2_RPM_RATIO: null;
    }   //getFlywheel2Rpm

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        shooter.cancel();
        cancelShootAction();
        stopFeeder();
    }   //cancel

    /**
     * This method starts zero calibrate of the subsystem: a pan or tilt without an absolute encoder stalls
     * against its hard stop. The pan angle is valid once its zero
     * calibration is done.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        TrcEvent panEvent = null;
        TrcEvent tiltEvent = null;

        if (shooter.getPanMotor() != null && PAN_DRIVE == PanTiltDrive.MotorEncoder)
        {
            panEvent = new TrcEvent(instanceName + ".panZeroCal");
            panEvent.setCallback(
                (ctxt, canceled) ->
                {
                    panAngleValid = !canceled;
                    shooter.tracer.traceInfo(
                        instanceName, "Pan zero calibration %s: pos=%.2f",
                        canceled? "canceled": "done", shooter.getPanMotor().getPosition());
                },
                null);
            shooter.getPanMotor().zeroCalibrate(
                owner, PanMotorParams.ZERO_CAL_POWER, panEvent, PanMotorParams.ZERO_CAL_TIMEOUT);
        }

        if (shooter.getTiltMotor() != null && TILT_DRIVE == PanTiltDrive.MotorEncoder)
        {
            tiltEvent = new TrcEvent(instanceName + ".tiltZeroCal");
            shooter.getTiltMotor().zeroCalibrate(
                owner, TiltMotorParams.ZERO_CAL_POWER, tiltEvent, TiltMotorParams.ZERO_CAL_TIMEOUT);
        }

        if (completionEvent != null)
        {
            if (panEvent == null && tiltEvent == null)
            {
                completionEvent.signal();
            }
            else
            {
                completionEvent.signalOnEvents(true, false, panEvent, tiltEvent);
            }
        }
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        // To tuck away the pan and tilt for turtle mode, add the code here.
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
            case ToggleAutoShoot:
                if (robot.autoShootTask == null)
                {
                    shooter.tracer.traceWarn(instanceName, "Auto Shoot needs TaskAutoShoot (useAutoShoot).");
                }
                else if (robot.autoShootTask.isActive())
                {
                    robot.autoShootTask.cancel();
                    shooter.tracer.traceInfo(instanceName, ">>>>> Cancel Auto Shoot");
                }
                else
                {
                    robot.autoShootTask.autoShoot(instanceName, null, 3, 6.0);
                    shooter.tracer.traceInfo(instanceName, ">>>>> Auto Shoot");
                }
                break;

            case ToggleManualShoot:
                if (shooter.isActive())
                {
                    cancelManualShoot();
                    shooter.tracer.traceInfo(instanceName, ">>>>> Cancel Manual Shoot");
                }
                else
                {
                    startManualShoot(defaultManualShootParams);
                }
                break;

            case ToggleManualTransfer:
                if (transfer != null)
                {
                    // Toggle on the actual motor state, so it also turns off a transfer started by a shoot.
                    if (transfer.getPower() == 0.0)
                    {
                        transfer.setPower(FeederParams.TRANSFER_POWER);
                        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Transfer On");
                    }
                    else
                    {
                        stopFeeder();
                        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Transfer Off");
                    }
                }
                else if (gate != null)
                {
                    boolean open = gate.getPosition() != FeederParams.GATE_OPEN_POS;
                    gate.setPosition(open? FeederParams.GATE_OPEN_POS: FeederParams.GATE_CLOSED_POS);
                    shooter.tracer.traceInfo(instanceName, ">>>>> Manual Gate " + (open? "Open": "Closed"));
                }
                break;

            case ToggleTargetTracking:
                if (isTargetTrackingEnabled())
                {
                    disableTargetTracking();
                }
                else
                {
                    enableTargetTracking(TargetParams.TRACK_FLYWHEEL_DEFAULT, HAS_TILT, HAS_PAN);
                }
                shooter.tracer.traceInfo(instanceName, ">>>>> TargetTracking=" + isTargetTrackingEnabled());
                break;

            case IncShooterVelocity:
            case DecShooterVelocity:
                if (action == ButtonAction.IncShooterVelocity)
                {
                    shootMotorVelocity.upValue();
                }
                else
                {
                    shootMotorVelocity.downValue();
                }
                dashboard.putNumber(DBKEY_TUNE_FLYWHEEL_RPM, shootMotorVelocity.getValue());
                shooter.tracer.traceInfo(
                    instanceName, ">>>>> Shooter velocity: %.0f RPM", shootMotorVelocity.getValue());
                break;

            case IncShooterVelIncrement:
            case DecShooterVelIncrement:
                if (action == ButtonAction.IncShooterVelIncrement)
                {
                    shootMotorVelocity.upIncrement();
                }
                else
                {
                    shootMotorVelocity.downIncrement();
                }
                shooter.tracer.traceInfo(
                    instanceName, ">>>>> Shooter velocity increment: %.0f RPM", shootMotorVelocity.getIncrement());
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
        // The power limits protect the mechanism from strong motors, with and without PID control.
        double tiltPower = inputs[0]*TiltMotorParams.POWER_LIMIT;
        double panPower = inputs[1]*PanMotorParams.POWER_LIMIT;
        TrcMotor tiltMotor = shooter.getTiltMotor();
        TrcMotor panMotor = shooter.getPanMotor();

        // Only when a stick has moved, so a stick at rest doesn't stop target tracking or an auto task.
        switch (action)
        {
            case Move:
                if (tiltMotor != null && tiltPower != prevMovePowers[0])
                {
                    tiltMotor.setPidPower(
                        tiltPower, TiltMotorParams.POWER_LIMIT, TiltMotorParams.MIN_POS, TiltMotorParams.MAX_POS,
                        true);
                    prevMovePowers[0] = tiltPower;
                }

                if (panMotor != null && panPower != prevMovePowers[1])
                {
                    if (isPanAngleValid())
                    {
                        panMotor.setPidPower(
                            panPower, PanMotorParams.POWER_LIMIT, PanMotorParams.MIN_POS, PanMotorParams.MAX_POS,
                            true);
                    }
                    prevMovePowers[1] = panPower;
                }
                break;

            case ManualMove:
                if (tiltMotor != null && tiltPower != prevManualPowers[0])
                {
                    tiltMotor.setPower(tiltPower);
                    prevManualPowers[0] = tiltPower;
                }

                if (panMotor != null && panPower != prevManualPowers[1])
                {
                    panMotor.setPower(panPower);
                    prevManualPowers[1] = panPower;
                }
                break;
        }
    }   //subsystemControl

    /**
     * This method is called to move the tune item if the subsystem owns it. Flywheel: GoToTarget spins it at the
     * Dashboard RPM, NextTargetUp/NextTargetDown step the RPM, Stop stops it. Pan and tilt: GoToTarget moves to the
     * Dashboard target, NextTargetUp/NextTargetDown to the next preset, Stop stops it (the pan only moves with a valid
     * angle).
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        boolean isMotor2 =
            shooter.getShootMotor2() != null && tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR2_NAME);

        if (isMotor2 || tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
        {
            if (action == TuneAction.Stop)
            {
                shooter.stopShootMotors();
            }
            else
            {
                double targetRpm =
                    action == TuneAction.GoToTarget? getTuneTarget():
                    action == TuneAction.NextTargetUp? shootMotorVelocity.upValue(): shootMotorVelocity.downValue();

                shootMotorVelocity.setValue(targetRpm);
                // Tune one motor at a time.
                shooter.setShootMotorRPM(isMotor2? null: targetRpm, isMotor2? targetRpm: null);
                dashboard.putNumber(DBKEY_TUNE_TARGET, targetRpm);
            }
        }
        else if (shooter.getPanMotor() != null && tuneItemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
        {
            if (action == TuneAction.Stop || isPanAngleValid())
            {
                tunePositionMotor(
                    action, shooter.getPanMotor(), PanMotorParams.MIN_POS, PanMotorParams.MAX_POS,
                    PanMotorParams.POWER_LIMIT);
            }
            else
            {
                shooter.tracer.traceWarn(instanceName, "Pan angle not valid, the pan doesn't move.");
            }
        }
        else if (shooter.getTiltMotor() != null && tuneItemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
        {
            tunePositionMotor(
                action, shooter.getTiltMotor(), TiltMotorParams.MIN_POS, TiltMotorParams.MAX_POS,
                TiltMotorParams.POWER_LIMIT);
        }
    }   //tuneSubsystem

    /**
     * This method publishes the NetworkTable entries for the subsystem to the Dashboard.
     */
    @Override
    public void publishToDashboard()
    {
        FrcDashboard frcDashboard = FrcDashboard.getInstance();

        frcDashboard.refreshKey(DBKEY_USE_SOTM, DefaultSettings.USE_SOTM);
        frcDashboard.refreshKey(DBKEY_AIM_BY_VISION, DefaultSettings.AIM_BY_VISION);
        frcDashboard.refreshKey(DBKEY_AIM_TIMEOUT, DefaultSettings.AIM_TIMEOUT);
        frcDashboard.refreshKey(DBKEY_USE_BANG_BANG, DefaultSettings.USE_BANG_BANG);
        frcDashboard.refreshKey(DBKEY_USE_METERED_FEED, DefaultSettings.USE_METERED_FEED);
        frcDashboard.refreshKey(DBKEY_TUNE_TARGET_DISTANCE, 0.0);
        frcDashboard.refreshKey(DBKEY_TUNE_FLYWHEEL_RPM, ShootMotorParams.DEF_VEL);
        frcDashboard.refreshKey(DBKEY_TUNE_FLYWHEEL2_RPM, ShootMotorParams.DEF_VEL);
        frcDashboard.refreshKey(DBKEY_TUNE_TILT_ANGLE, TiltMotorParams.MIN_POS);
        frcDashboard.refreshKey(DBKEY_TUNE_METERED_FEED, false);
    }   //publishToDashboard

    /**
     * This method appends the shooter state to its data log entries: flywheels, pan, tilt, feeder and the elements
     * left.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        TrcMotor motor = shooter.getShootMotor1();

        flywheelRpmEntry.append(shooter.getShootMotor1RPM());
        flywheelTargetRpmEntry.append(shooter.getShootMotor1TargetRPM());
        flywheelPowerEntry.append(motor.getPower());
        if (slowLoop)
        {
            flywheelCurrentEntry.append(motor.getCurrent());
        }

        if (shooter.getShootMotor2() != null)
        {
            flywheel2RpmEntry.append(shooter.getShootMotor2RPM());
            flywheel2TargetRpmEntry.append(shooter.getShootMotor2TargetRPM());
        }

        motor = shooter.getPanMotor();
        if (motor != null)
        {
            panAngleEntry.append(motor.getPosition());
            panTargetEntry.append(motor.getPidTarget());
            panPowerEntry.append(motor.getPower());
        }

        motor = shooter.getTiltMotor();
        if (motor != null)
        {
            tiltAngleEntry.append(motor.getPosition());
            tiltTargetEntry.append(motor.getPidTarget());
            tiltPowerEntry.append(motor.getPower());
        }

        if (transfer != null)
        {
            feederEntry.append(transfer.getPower());
        }
        else if (gate != null)
        {
            feederEntry.append(gate.getPosition());
        }

        if (shootSequencer != null)
        {
            elementsEntry.append(shootSequencer.getBallsRemaining());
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
                lineNum++, "%sFlywheel: power=%.3f, current=%.3f, rpm=%.0f/%.0f",
                SUBSYSTEM_NAME, flywheelPowerEntry.getLastValue(), flywheelCurrentEntry.getLastValue(),
                flywheelRpmEntry.getLastValue(), flywheelTargetRpmEntry.getLastValue());
            if (shooter.getShootMotor2() != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sFlywheel2: rpm=%.0f/%.0f",
                    SUBSYSTEM_NAME, flywheel2RpmEntry.getLastValue(), flywheel2TargetRpmEntry.getLastValue());
            }

            if (shooter.getPanMotor() != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sPan: power=%.3f, pos=%.1f/%.1f, valid=%s",
                    SUBSYSTEM_NAME, panPowerEntry.getLastValue(), panAngleEntry.getLastValue(),
                    panTargetEntry.getLastValue(), isPanAngleValid());
            }

            if (shooter.getTiltMotor() != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sTilt: power=%.3f, pos=%.1f/%.1f",
                    SUBSYSTEM_NAME, tiltPowerEntry.getLastValue(), tiltAngleEntry.getLastValue(),
                    tiltTargetEntry.getLastValue());
            }

            if (shootSequencer != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sFeeder: %s=%.3f, elementsLeft=%.0f",
                    SUBSYSTEM_NAME, transfer != null? "power": "gatePos", feederEntry.getLastValue(),
                    elementsEntry.getLastValue());
            }
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard if the subsystem owns
     * it. The target of the pan and tilt is where they are, so they don't move before the target is changed.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        TrcMotor panMotor = shooter.getPanMotor();
        TrcMotor tiltMotor = shooter.getTiltMotor();

        if (tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
        {
            putTuneParams(
                ShootMotorParams.motorPidParams, shootMotorVelocity.getValue(), shooter::getShootMotor1RPM,
                shooter::getShootMotor1TargetRPM);
        }
        else if (shooter.getShootMotor2() != null && tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR2_NAME))
        {
            putTuneParams(
                ShootMotorParams.motor2PidParams, shootMotorVelocity.getValue(), shooter::getShootMotor2RPM,
                shooter::getShootMotor2TargetRPM);
        }
        else if (panMotor != null && tuneItemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
        {
            putTuneParams(
                PanMotorParams.motorPidParams, panMotor.getPosition(), panMotor::getPosition, panMotor::getPidTarget);
            if (PanMotorParams.USE_MOTION_PROFILE)
            {
                putTuneProfile(
                    new TrcMotorModel.ProfileLimits(
                        PanMotorParams.PROFILE_MAX_VEL, PanMotorParams.PROFILE_MAX_ACCEL,
                        PanMotorParams.PROFILE_MAX_DECEL, PanMotorParams.PROFILE_NEG_MAX_VEL,
                        PanMotorParams.PROFILE_NEG_MAX_ACCEL, PanMotorParams.PROFILE_NEG_MAX_DECEL));
            }
        }
        else if (tiltMotor != null && tuneItemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
        {
            putTuneParams(
                TiltMotorParams.motorPidParams, tiltMotor.getPosition(), tiltMotor::getPosition,
                tiltMotor::getPidTarget);
            if (TiltMotorParams.USE_MOTION_PROFILE)
            {
                putTuneProfile(
                    new TrcMotorModel.ProfileLimits(
                        TiltMotorParams.PROFILE_MAX_VEL, TiltMotorParams.PROFILE_MAX_ACCEL,
                        TiltMotorParams.PROFILE_MAX_DECEL, TiltMotorParams.PROFILE_NEG_MAX_VEL,
                        TiltMotorParams.PROFILE_NEG_MAX_ACCEL, TiltMotorParams.PROFILE_NEG_MAX_DECEL));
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
        TrcMotor.PidParams pidParams = getTuneParams();
        TrcMotor motor = null;

        if (tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
        {
            motor = shooter.getShootMotor1();
            motor.setVelocityPidParameters(pidParams, null);
        }
        else if (shooter.getShootMotor2() != null && tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR2_NAME))
        {
            motor = shooter.getShootMotor2();
            motor.setVelocityPidParameters(pidParams, null);
        }
        else if (shooter.getPanMotor() != null && tuneItemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
        {
            motor = shooter.getPanMotor();
            motor.setPositionPidParameters(pidParams, null);
            applyTuneProfile(motor);
        }
        else if (shooter.getTiltMotor() != null && tuneItemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
        {
            motor = shooter.getTiltMotor();
            motor.setPositionPidParameters(pidParams, null);
            applyTuneProfile(motor);
        }

        if (motor != null)
        {
            shooter.tracer.traceInfo(instanceName, "Tune %s: pidParams=%s", tuneItemName, pidParams);
        }
    }   //updateParamsFromDashboard

}   //class Shooter
