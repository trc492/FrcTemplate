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
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHEPIXYRWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package teamcode;

import org.wpilib.fields.Fields;
import org.wpilib.system.Filesystem;

import teamcode.gamepadprofiles.DefaultProfile;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.DriveBase.RobotType;
import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcField;

/**
 * This class contains robot and subsystem constants and parameters.
 */
public class RobotParams
{
    /**
     * This class contains robot preferences. It enables/disables various robot features. This is especially useful
     * during robot development where some subsystems may not be available or ready yet. By disabling unavailable
     * subsystems, one can test the rest of the robot without the fear of code crashing when some subsystems are not
     * found.
     */
    public static class Preferences
    {
        // Global config
        public static final RobotType robotType                 = RobotType.SwerveRobot;
        public static final boolean inCompetition               = false;
        public static final boolean hybridMode                  = false;
        public static final boolean useTraceLog                 = true;
        // Data log: the subsystem data of each mode in a wpilog file next to the trace log, for AdvantageScope.
        public static final boolean useDataLog                  = true;
        // Sensors and Indicators
        public static final boolean usePressureSensor           = false;
        // Driver feedback
        // Status Update: Dashboard Update may affect robot loop time, don't do it when in competition.
        public static final boolean updateDashboard             = !inCompetition;   // Start up default value.
        public static final boolean useLED                      = false;
        public static final boolean useRumble                   = false;
        public static final boolean hasDriverGameController     = true;
        public static final boolean hasOperatorGameController   = true;
        // Gamepad profiles selected at the start (see gamepadprofiles), the dashboard can select others.
        public static final String driverId                     = DefaultProfile.ID;
        public static final String operatorId                   = DefaultProfile.ID;
        // Vision
        public static final boolean useVision                   = false;
        public static final boolean showVisionStatus            = !inCompetition;
        public static final boolean usePhotonVision             = true;
        public static final boolean useStreamCamera             = false;
        public static final boolean visionLocalizationEnabled   = true;
        // Master switches for Subsystems
        public static final boolean useSubsystems               = true;
        public static final boolean showSubsystemStatus         = true;
        public static final boolean zeroCalSubsystems           = false;
        public static final String testSubsystemName            = null;
        // Drive Base Subsystem
        public static final boolean useDriveBase                = false;
        public static final boolean debugDriveBase              = false;
        public static final boolean debugPidDrive               = false;
        public static final boolean showDriveGraph              = false;
        public static final boolean showDrivePower              = false;
        public static final boolean useGyroAssist               = false;
        // Sample subsystems: turn on the ones the robot has. Two of them may use the same buttons (see DefaultProfile).
        public static final boolean useMotorArm                 = false;
        public static final boolean useCrServoArm               = false;
        public static final boolean useTelescopeArm             = false;
        public static final boolean useElevator                 = false;
        public static final boolean useTurret                   = false;
        public static final boolean useIntake                   = false;
        public static final boolean useShooter                  = false;
        public static final boolean useDiffyWrist               = false;
        public static final boolean useDiffyMotorWrist          = false;
        public static final boolean useServoWrist               = false;
        public static final boolean useServoExtender            = false;
        public static final boolean useServoClaw                = false;
        public static final boolean useLatch                    = false;
        // Auto Tasks
        public static final boolean useAutoShoot                = false;
        public static final boolean useAutoPickup               = false;
    }   //class Preferences

    /**
     * This class contains the Robot Hardware Configurations.
     */
    public static class HwConfig
    {
        // Joystick ports.
        public static final int XBOX_DRIVER_CONTROLLER          = 0;
        public static final int XBOX_OPERATOR_CONTROLLER        = 1;
        // CAN Bus Names
        // CAN bus of the devices created without a CAN bus name. It must be a SystemCore CAN port (can_s0 to can_s4).
        public static final String CANBUS_DEFAULT               = "can_s0";
        public static final String CANBUS_CANIVORE              = "CANivore_CanBus";
        // CAN IDs.
        public static final int CANID_PCM                       = 2;
        public static final int CANID_PIGEON2                   = 10;
        // Drive Motor CAN IDs.
        public static final int CANID_FLDRIVE_MOTOR             = 3;    //Orange
        public static final int CANID_FRDRIVE_MOTOR             = 4;    //Yellow
        public static final int CANID_BLDRIVE_MOTOR             = 5;    //Green
        public static final int CANID_BRDRIVE_MOTOR             = 6;    //Blue
        // Swerve CAN IDs.
        public static final int CANID_FLSTEER_MOTOR             = 13;   //Orange
        public static final int CANID_FRSTEER_MOTOR             = 14;   //Yellow
        public static final int CANID_BLSTEER_MOTOR             = 15;   //Green
        public static final int CANID_BRSTEER_MOTOR             = 16;   //Blue
        public static final int CANID_FLSTEER_ENCODER           = 23;   //Orange
        public static final int CANID_FRSTEER_ENCODER           = 24;   //Yellow
        public static final int CANID_BLSTEER_ENCODER           = 25;   //Green
        public static final int CANID_BRSTEER_ENCODER           = 26;   //Blue
        // Subsystem CAN IDs. Change them to the ones of the robot and delete the ones it does not have.
        public static final int CANID_MOTORARM_PRIMARY          = 30;
        public static final int CANID_MOTORARM_FOLLOWER         = 31;
        public static final int CANID_MOTORARM_ENCODER          = 32;
        public static final int CANID_ELEVATOR_PRIMARY          = 33;
        public static final int CANID_ELEVATOR_FOLLOWER         = 34;
        public static final int CANID_TURRET_MOTOR              = 35;
        public static final int CANID_TURRET_FOLLOWER           = 36;
        public static final int CANID_TURRET_ENCODER            = 37;
        public static final int CANID_TELESCOPE_MOTOR           = 38;
        public static final int CANID_TELESCOPE_FOLLOWER        = 39;
        public static final int CANID_ELBOW_MOTOR               = 40;
        public static final int CANID_ELBOW_FOLLOWER            = 41;
        public static final int CANID_ELBOW_ENCODER             = 42;
        public static final int CANID_INTAKE_PRIMARY            = 43;
        public static final int CANID_INTAKE_FOLLOWER           = 44;
        public static final int CANID_WRIST_MOTOR1              = 45;
        public static final int CANID_WRIST_MOTOR2              = 46;
        public static final int CANID_SHOOTER_MOTOR1            = 47;
        public static final int CANID_SHOOTER_MOTOR2            = 48;
        public static final int CANID_PAN_MOTOR                 = 49;
        public static final int CANID_PAN_FOLLOWER              = 50;
        public static final int CANID_PAN_ENCODER               = 51;
        public static final int CANID_TILT_MOTOR                = 52;
        public static final int CANID_TILT_FOLLOWER             = 53;
        public static final int CANID_TILT_ENCODER              = 54;
        public static final int CANID_FEEDER_MOTOR              = 55;

        // Analog Input ports.
        public static final int AIN_ULTRASONIC                  = 0;
        public static final int AIN_PRESSURE_SENSOR             = 0;
        public static final int AIN_CRSERVOARM_ENCODER          = 2;
        public static final int AIN_PAN_ENCODER                 = 2;
        public static final int AIN_TILT_ENCODER                = 5;
        public static final int AIN_INTAKE_FRONT_SENSOR         = 0;
        public static final int AIN_INTAKE_BACK_SENSOR          = 1;
        public static final int AIN_CLAW_SENSOR                 = 2;
        public static final int AIN_WRIST_ENCODER1              = 2;
        public static final int AIN_WRIST_ENCODER2              = 3;

        // Digital Input/Output ports. SystemCore has the Smart I/O ports 0 to 5 for digital, analog and PWM together,
        // so the samples use the same ones. Give every device of the robot its own port.
        public static final int DIO_MOTORARM_LOWER_LIMIT        = 0;
        public static final int DIO_MOTORARM_UPPER_LIMIT        = 1;
        public static final int DIO_CRSERVOARM_LOWER_LIMIT      = 3;
        public static final int DIO_CRSERVOARM_UPPER_LIMIT      = 4;
        public static final int DIO_TELESCOPE_LOWER_LIMIT       = 0;
        public static final int DIO_TELESCOPE_UPPER_LIMIT       = 1;
        public static final int DIO_ELBOW_LOWER_LIMIT           = 2;
        public static final int DIO_ELBOW_UPPER_LIMIT           = 3;
        public static final int DIO_ELEVATOR_LOWER_LIMIT        = 0;
        public static final int DIO_ELEVATOR_UPPER_LIMIT        = 1;
        public static final int DIO_TURRET_LOWER_LIMIT          = 0;
        public static final int DIO_TURRET_UPPER_LIMIT          = 1;
        public static final int DIO_INTAKE_FRONT_SENSOR         = 0;
        public static final int DIO_INTAKE_BACK_SENSOR          = 1;
        public static final int DIO_CLAW_SENSOR                 = 2;

        // PWM channels.
        public static final int NUM_LEDS                        = 30;
        public static final int PWM_CHANNEL_LED                 = 0;
        public static final int PWM_CRSERVOARM_PRIMARY          = 0;
        public static final int PWM_CRSERVOARM_FOLLOWER         = 1;
        public static final int PWM_PAN_SERVO                   = 0;
        public static final int PWM_PAN_FOLLOWER                = 1;
        public static final int PWM_TILT_SERVO                  = 3;
        public static final int PWM_TILT_FOLLOWER               = 4;
        public static final int PWM_GATE_SERVO                  = 5;
        public static final int PWM_WRIST_SERVO1                = 0;
        public static final int PWM_WRIST_SERVO2                = 1;
        public static final int PWM_SERVOWRIST_SERVO            = 0;
        public static final int PWM_SERVOWRIST_FOLLOWER         = 1;
        public static final int PWM_SERVOEXTENDER_SERVO         = 0;
        public static final int PWM_SERVOEXTENDER_FOLLOWER      = 1;
        public static final int PWM_CLAW_SERVO                  = 0;
        public static final int PWM_CLAW_FOLLOWER               = 1;
        public static final int PWM_LATCH_SERVO                 = 0;
        public static final int PWM_LATCH_FOLLOWER              = 1;

        // Relay channels.

        // Pneumatic channels.
    }   //class HwConfig

    /**
     * This class contains Robot parameters.
     */
    public static class Robot
    {
        public static final String VOL_PATH                     = "/u";
        public static final String DEF_VOL_PATH                 = Filesystem.getOperatingDirectory().getPath();
        public static final String TEAM_FOLDER_NAME             = "/trc492";
        public static final String STEER_ZERO_CAL_FILE_NAME     = "/SteerZeroCalibration.txt";
        public static final TrcDriveBase.BaseParams baseParams  = getRobotBaseParams();

        /**
         * This method returns the drive base parameters of the selected robot type, including the robot dimensions.
         *
         * @return selected drive base parameters.
         */
        private static TrcDriveBase.BaseParams getRobotBaseParams()
        {
            TrcDriveBase.BaseParams baseParams;

            switch (Preferences.robotType)
            {
                case SwerveRobot:
                    baseParams = DriveBase.SwerveRobotInfo.baseParams;
                    break;

                case MecanumRobot:
                    baseParams = DriveBase.MecanumRobotInfo.baseParams;
                    break;

                case DifferentialRobot:
                    baseParams = DriveBase.DifferentialRobotInfo.baseParams;
                    break;

                case VisionOnly:
                default:
                    // Empty parameters, so that code that uses them doesn't get a null pointer.
                    baseParams = new TrcDriveBase.BaseParams();
                    break;
            }

            return baseParams;
        }   //getRobotBaseParams
    }   //class Robot

    /**
     * This class contains season specific game element information.
     */
    public static class Game
    {
        //
        // Game time.
        //
        public static final double AUTONOMOUS_PERIOD            = 15.0;     // in seconds
        public static final double TELEOP_PERIOD                = 135.0;    // in seconds
        public static final double ENDGAME_THRESHOLD            = 20.0;     // in seconds
        //
        // Field configuration and dimensions in inches. Field poses are measured from the center of the field: X is
        // toward the blue alliance wall, Y is to the left of it. A red driver looks along X, so heading 0 is straight
        // ahead for red. All poses here are written for RED, Robot converts them for BLUE (adjustPoseByAlliance and
        // adjustPathByAlliance).
        //
        // Change it to the field of this season's game.
        public static final Fields FIELD                        = Fields.FRC_2026_REBUILT_WELDED;
        public static final boolean mirroredField               = false;
        public static final double fieldWidth                   = TrcField.getFieldWidth();
        public static final double fieldLength                  = TrcField.getFieldLength();
        public static final double halfFieldWidth               = fieldWidth / 2.0;
        public static final double halfFieldLength              = fieldLength / 2.0;
        //
        // AprilTag Poses
        //
        private static TrcPose2d[] getAprilTagFieldPoses()
        {
            // Tag IDs start at 1. The entry of an ID that the field doesn't have is null.
            int maxId = TrcField.getField().getTags().stream().mapToInt(tag -> tag.getID()).max().orElse(0);
            TrcPose2d[] poses = new TrcPose2d[maxId];

            for (int i = 0; i < poses.length; i++)
            {
                poses[i] = TrcField.getAprilTagFieldPose(i + 1);
                TrcDbgTrace.globalTraceDebug("AprilTagPoses", "[%d] %s", i, poses[i]);
            }

            return poses;
        }   //getAprilTagFieldPoses

        public static final TrcPose2d[] aprilTagFieldPoses      = getAprilTagFieldPoses();
        //
        // Robot starting positions: the front of the robot touches the red alliance wall. Position 1 is on the driver's
        // right side.
        //
        public static final double STARTPOS_RED_X               = -halfFieldLength + Robot.baseParams.robotLength/2.0;
        public static final double STARTPOS_1_Y                 = -halfFieldWidth + 42.19;
        public static final double STARTPOS_2_Y                 = -halfFieldWidth + 108.19;
        public static final double STARTPOS_3_Y                 = -halfFieldWidth + 174.19;
        public static final TrcPose2d STARTPOS_RED_1            =
            new TrcPose2d(STARTPOS_RED_X, STARTPOS_1_Y, 180.0);
        public static final TrcPose2d STARTPOS_RED_2            =
            new TrcPose2d(STARTPOS_RED_X, STARTPOS_2_Y, 180.0);
        public static final TrcPose2d STARTPOS_RED_3            =
            new TrcPose2d(STARTPOS_RED_X, STARTPOS_3_Y, 180.0);
        public static final TrcPose2d[] startPoses              =
        {
            STARTPOS_RED_1, STARTPOS_RED_2, STARTPOS_RED_3
        };
        //
        // Game element locations.
        //
    }   //class Game

}   //class RobotParams
