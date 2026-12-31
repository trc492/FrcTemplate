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

import frclib.driverio.FrcDashboard;
import trclib.subsystem.TrcDriveSubsystem;

/**
 * This class contains Dashboard constants and parameters.
 */
public class Dashboard
{
    // Preferences.
    public static final String DBKEY_PREFERENCE_UPDATE_DASHBOARD    = "Preferences/UpdateDashboard";
    public static final String DBKEY_PREFERENCE_VISION_STATUS       = "Preferences/VisionStatus";
    public static final String DBKEY_PREFERENCE_SUBSYSTEM_STATUS    = "Preferences/SubsystemStatus";
    public static final String DBKEY_PREFERENCE_SUBSYSTEM_ZEROCAL   = "Preferences/SubsystemZeroCal";
    public static final String DBKEY_PREFERENCE_USE_RUMBLE          = "Preferences/UseRumble";

    // Vision.
    public static final String DBKEY_VISION_RELOCALIZE              = "Vision/Relocalize";
    public static final String DBKEY_VISION_CAM1_PIPELINE           = "Vision/Cam1Pipeline";        //Choices
    public static final String DBKEY_VISION_CAM2_PIPELINE           = "Vision/Cam2Pipeline";        //Choices

    // Autonomous choices.
    public static final String DBKEY_AUTO_ALLIANCE                  = "Auto/Alliance";              //Choices
    public static final String DBKEY_AUTO_STRATEGY                  = "Auto/Strategy";              //Choices
    public static final String DBKEY_AUTO_START_POS                 = "Auto/StartPos";              //Choices
    public static final String DBKEY_AUTO_START_DELAY               = "Auto/StartDelay";            //Number

    public static final String DBKEY_AUTO_PATHFILE                  = "Auto/PathFile";              //String
    public static final String DBKEY_AUTO_X_DRIVE_DISTANCE          = "Auto/XDriveDistance";        //Number
    public static final String DBKEY_AUTO_Y_DRIVE_DISTANCE          = "Auto/YDriveDistance";        //Number
    public static final String DBKEY_AUTO_TURN_ANGLE                = "Auto/TurnAngle";             //Number
    public static final String DBKEY_AUTO_TURN_POWER                = "Auto/TurnPower";             //Number
    public static final String DBKEY_AUTO_DRIVE_TIME                = "Auto/DriveTime";             //Number
    public static final String DBKEY_AUTO_DRIVE_POWER               = "Auto/DrivePower";            //Number

    public static final String DBKEY_AUTO_CHOICES_SUBMIT            = "Auto/ChoicesSubmit";         //Boolean

    // TeleOp.
    public static final String DBKEY_TELEOP_DRIVER_PROFILE          = "TeleOp/DriverProfile";       //Choices
    public static final String DBKEY_TELEOP_OPERATOR_PROFILE        = "TeleOp/OperatorProfile";     //Choices

    // Test choices.
    public static final String DBKEY_TEST_TESTS                     = "Test/Tests";
    public static final String DBKEY_TEST_X_TARGET                  = "Test/XTarget";
    public static final String DBKEY_TEST_Y_TARGET                  = "Test/YTarget";
    public static final String DBKEY_TEST_TURN_TARGET               = "Test/TurnTarget";
    public static final String DBKEY_TEST_DRIVE_POWER               = "Test/DrivePower";
    public static final String DBKEY_TEST_TURN_POWER                = "Test/TurnPower";
    public static final String DBKEY_TEST_DRIVE_TIME                = "Test/DriveTime";

    private static FrcDashboard dashboard;

    /**
     * Constructor: Creates an instance of the object and publishes the keys in the Network Table.
     */
    public Dashboard()
    {
        dashboard = FrcDashboard.getInstance();
        // Preferences.
        dashboard.refreshKey(DBKEY_PREFERENCE_UPDATE_DASHBOARD, RobotParams.Preferences.updateDashboard);
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_DEBUG_DRIVEBASE, RobotParams.Preferences.debugDriveBase);
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_DEBUG_PIDDRIVE, RobotParams.Preferences.debugPidDrive);
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_SHOW_DRIVE_GRAPH, RobotParams.Preferences.showDriveGraph);
        dashboard.refreshKey(DBKEY_PREFERENCE_VISION_STATUS, RobotParams.Preferences.showVisionStatus);
        dashboard.refreshKey(DBKEY_PREFERENCE_SUBSYSTEM_STATUS, RobotParams.Preferences.showSubsystemStatus);
        dashboard.refreshKey(DBKEY_PREFERENCE_SUBSYSTEM_ZEROCAL, RobotParams.Preferences.zeroCalSubsystems);
        dashboard.refreshKey(DBKEY_PREFERENCE_USE_RUMBLE, RobotParams.Preferences.useRumble);
        // Drive Base.
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_ROBOT_POSE, "");
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_GYRO_YAW, 0.0);
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_ROBOT_VEL, "");
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_DRIVE_ENC, "");
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_STEER_FRONT, "");
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_STEER_BACK, "");
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_XPID_INFO, "");
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_YPID_INFO, "");
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_TURNPID_INFO, "");
        // Vision.
        dashboard.refreshKey(DBKEY_VISION_RELOCALIZE, RobotParams.Preferences.visionLocalizationEnabled);
        // Autonomous.
        dashboard.refreshKey(DBKEY_AUTO_CHOICES_SUBMIT, false);
        // TeleOp.
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_DRIVE_NORMAL_SCALE, TrcDriveSubsystem.DEF_DRIVE_NORMAL_SCALE);
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_DRIVE_SLOW_SCALE, TrcDriveSubsystem.DEF_DRIVE_SLOW_SCALE);
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_TURN_NORMAL_SCALE, TrcDriveSubsystem.DEF_TURN_NORMAL_SCALE);
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_TURN_SLOW_SCALE, TrcDriveSubsystem.DEF_TURN_SLOW_SCALE);
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_SHOW_DRIVE_POWER, RobotParams.Preferences.showDrivePower);
        dashboard.refreshKey(TrcDriveSubsystem.DBKEY_DRIVE_POWER, "");
    }   //Dashboard

    /**
     * This method is called periodically to check the Dashboard switch for enabling/disabling Dashboard update.
     */
    public static void checkDashboardUpdateEnabled()
    {
        boolean updateDashboard = dashboard.getBoolean(
            Dashboard.DBKEY_PREFERENCE_UPDATE_DASHBOARD, RobotParams.Preferences.updateDashboard);
        boolean updateEnabled = dashboard.isDashboardUpdateEnabled();

        if (!updateEnabled && updateDashboard)
        {
            dashboard.enableDashboardUpdate(1, true);
        }
        else if (updateEnabled && !updateDashboard)
        {
            dashboard.disableDashboardUpdate();
        }
    }   //checkDashboardUpdateEnabled

}   //class Dashboard
