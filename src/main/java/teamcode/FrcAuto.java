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
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package teamcode;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;

import frclib.driverio.FrcChoiceMenu;
import frclib.driverio.FrcDashboard;
import frclib.robotcore.FrcRobot;
import teamcode.autocommands.CmdAutoStartPos1;
import teamcode.autocommands.CmdAutoStartPos1V3;
import trclib.command.CmdCoroutine;
import trclib.command.CmdPidDrive;
import trclib.command.CmdPurePursuitDrive;
import trclib.command.CmdTimedDrive;
import trclib.pathdrive.TrcPose2d;
import trclib.pathdrive.TrcPurePursuitDrive;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcRobot.RunMode;

/**
 * This class implements the code to run in Autonomous Mode.
 */
public class FrcAuto implements TrcRobot.RobotMode
{
    private static final String moduleName = FrcAuto.class.getSimpleName();
    //
    // Auto choices enums.
    //
    public enum AutoStrategy
    {
        AUTO,
        AUTO_V3,
        PP_DRIVE,
        PID_DRIVE,
        TIMED_DRIVE,
        DO_NOTHING
    }   //enum AutoStrategy

    public enum AutoStartPos
    {
        START_POS_1(0),
        START_POS_2(1),
        START_POS_3(2);
        // The value can be used as index into arrays if necessary.
        public int value;
        AutoStartPos(int value)
        {
            this.value = value;
        }   //AutoStartPos
    }   //enum AutoStartPos

    /**
     * This class encapsulates all user choices for autonomous mode from the smart dashboard.
     *
     * To add an autonomous choice, follow the steps below:
     * 1. Add a DBKEY string constant.
     * 2. If the choice is a choice menu, create a FrcChoiceMenu variable for it, create the enum type if necessary,
     *    add code to create the FrcChoiceMenu object and add choices to it.
     * 3. Publish the new choice to the Dashboard (refreshKey) with its default value if necessary.
     * 4. Add a getter method for the new choice.
     * 5. Add an entry of the new choice to the toString method.
     */
    public static class AutoChoices
    {
        private final FrcDashboard dashboard = FrcDashboard.getInstance();
        // Choice menus
        private final FrcChoiceMenu<Alliance> allianceMenu;
        private final FrcChoiceMenu<AutoStrategy> autoStrategyMenu;
        private final FrcChoiceMenu<AutoStartPos> autoStartPosMenu;

        public Alliance alliance;
        public AutoStrategy strategy;
        public AutoStartPos startPos;
        public double startDelay;

        public String pathFile;
        public double xDriveDistance;
        public double yDriveDistance;
        public double turnAngle;
        public double driveTime;
        public double drivePower;
        public double turnPower;

        /**
         * Constructor: Creates an instance of the object and publishes the choices on the dashboard.
         */
        public AutoChoices()
        {
            //
            // Create autonomous mode specific choice menus.
            //
            allianceMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_AUTO_ALLIANCE);
            autoStrategyMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_AUTO_STRATEGY);
            autoStartPosMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_AUTO_START_POS);
            //
            // Populate autonomous mode choice menus.
            //
            allianceMenu.addChoice("Red", Alliance.RED, true, false);
            allianceMenu.addChoice("Blue", Alliance.BLUE, false, true);

            autoStrategyMenu.addChoice("Auto", AutoStrategy.AUTO);
            autoStrategyMenu.addChoice("Auto (Commands v3)", AutoStrategy.AUTO_V3);
            autoStrategyMenu.addChoice("Pure Pursuit Drive", AutoStrategy.PP_DRIVE);
            autoStrategyMenu.addChoice("PID Drive", AutoStrategy.PID_DRIVE);
            autoStrategyMenu.addChoice("Timed Drive", AutoStrategy.TIMED_DRIVE);
            autoStrategyMenu.addChoice("Do Nothing", AutoStrategy.DO_NOTHING, true, true);

            autoStartPosMenu.addChoice("Start Position 1", AutoStartPos.START_POS_1, true, false);
            autoStartPosMenu.addChoice("Start Position 2", AutoStartPos.START_POS_2);
            autoStartPosMenu.addChoice("Start Position 3", AutoStartPos.START_POS_3, false, true);
            //
            // Initialize dashboard with default choice values.
            //
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_START_DELAY, 0.0);

            dashboard.refreshKey(Dashboard.DBKEY_AUTO_PATHFILE, "DrivePath.csv");
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_X_DRIVE_DISTANCE, 0.0);      // in feet
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_Y_DRIVE_DISTANCE, 0.0);      // in feet
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_TURN_ANGLE, 0.0);            // in degrees
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_DRIVE_TIME, 0.0);            // in seconds
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_DRIVE_POWER, 0.5);
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_TURN_POWER, 0.5);
        }   //AutoChoices

        /**
         * This method reads the choices from the dashboard.
         */
        public void fetchChoices()
        {
            // Get alliance info from FMS if one is connected. If not, get it from dashboard.
            Alliance menuAlliance = allianceMenu.getCurrentChoiceObject();
            alliance = RobotState.isFMSAttached()? MatchState.getAlliance().orElse(menuAlliance): menuAlliance;
            strategy = autoStrategyMenu.getCurrentChoiceObject();
            startPos = autoStartPosMenu.getCurrentChoiceObject();
            startDelay = dashboard.getNumber(Dashboard.DBKEY_AUTO_START_DELAY, 0.0);

            pathFile = dashboard.getString(Dashboard.DBKEY_AUTO_PATHFILE, "DrivePath.csv");
            xDriveDistance = dashboard.getNumber(Dashboard.DBKEY_AUTO_X_DRIVE_DISTANCE, 0.0);
            yDriveDistance = dashboard.getNumber(Dashboard.DBKEY_AUTO_Y_DRIVE_DISTANCE, 0.0);
            turnAngle = dashboard.getNumber(Dashboard.DBKEY_AUTO_TURN_ANGLE, 0.0);
            driveTime = dashboard.getNumber(Dashboard.DBKEY_AUTO_DRIVE_TIME, 0.0);
            drivePower = dashboard.getNumber(Dashboard.DBKEY_AUTO_DRIVE_POWER, 0.5);
            turnPower = dashboard.getNumber(Dashboard.DBKEY_AUTO_TURN_POWER, 0.5);
        }   //fetchChoices

        @Override
        public String toString()
        {
            return "alliance=\"" + alliance + "\" " +
                   "strategy=\"" + strategy + "\" " +
                   "startPos=\"" + startPos + "\" " +
                   "startDelay=" + startDelay + " sec " +

                   "pathFile=\"" + pathFile + "\" " +
                   "xDistance=" + xDriveDistance + " ft " +
                   "yDistance=" + yDriveDistance + " ft " +
                   "turnDegrees=" + turnAngle + " deg " +
                   "driveTime=" + driveTime + " sec " +
                   "drivePower=" + drivePower + " " +
                   "turnPower=" + turnPower;
        }   //toString

    }   //class AutoChoices

    //
    // Global objects.
    //

    public static final AutoChoices autoChoices = new AutoChoices();
    private final Robot robot;
    private final TrcCommand auto;
    private final TrcCommand autoV3;
    // Drives the path file of the dashboard, null if there is no drive base.
    private final CmdPurePursuitDrive pathAuto;
    private boolean pathLoaded = false;
    private TrcCommand autoCommand;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object to access all robot hardware and subsystems.
     */
    public FrcAuto(Robot robot)
    {
        //
        // Create and initialize global objects.
        //
        this.robot = robot;
        auto = new CmdAutoStartPos1(robot, autoChoices);
        autoV3 = new CmdCoroutine(new CmdAutoStartPos1V3(robot, autoChoices).createCommand());
        pathAuto = robot.robotBase != null?
            new CmdPurePursuitDrive(
                moduleName + ".pathAuto", robot.robotBase.driveBase,
                robot.robotInfo.baseParams.xDrivePidCoeffs, robot.robotInfo.baseParams.yDrivePidCoeffs,
                robot.robotInfo.baseParams.turnPidCoeffs, robot.robotInfo.baseParams.pathVelPidCoeffs): null;
    }   //FrcAuto

    /**
     * This method reads the path file if the Pure Pursuit Drive strategy is chosen. It is called when the dashboard
     * choices are submitted, because reading a file takes too long for the start of Autonomous. A file that can't be
     * read is reported, and the robot will not move.
     */
    public void loadPath()
    {
        pathLoaded = false;
        if (pathAuto != null && autoChoices.strategy == AutoStrategy.PP_DRIVE)
        {
            String path = FrcRobot.getTeamFolderPath() + "/" + autoChoices.pathFile;

            try
            {
                pathAuto.setPath(
                    new TrcPurePursuitDrive.PathParams()
                        .setOutputLimits(autoChoices.drivePower, autoChoices.turnPower)
                        .setMotionProfile(
                            robot.robotInfo.baseParams.profiledMaxDriveVelocity,
                            robot.robotInfo.baseParams.profiledMaxDriveAcceleration,
                            robot.robotInfo.baseParams.profiledMaxDriveDeceleration)
                        .setPath(false, path, false));
                pathLoaded = true;
            }
            catch (RuntimeException e)
            {
                robot.globalTracer.traceErr(moduleName, "Can't read the path file %s: %s", path, e.getMessage());
            }
        }
    }   //loadPath

    /**
     * This method checks if an autonomous command is running.
     *
     * @return true if autonomous command is running, false otherwise.
     */
    public boolean isAutoActive()
    {
        return autoCommand != null && autoCommand.isActive();
    }   //isAutoActive

    //
    // Implements TrcRobot.RunMode.
    //

    /**
     * This method is called when the autonomous mode is about to start. Typically, you put code that will prepare
     * the robot for start of autonomous here such as creating autonomous command according to the chosen autonomous
     * strategy, initializing autonomous command and enabling/configuring sensors and subsystems that are necessary
     * for the autonomous command.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void startMode(RunMode prevMode, RunMode nextMode)
    {
        robot.globalTracer.traceInfo(moduleName, "AutoChoices: " + autoChoices);
        // Robot has set the robot start position already.
        autoCommand = null;
        //
        // Create autonomous command.
        //
        switch (autoChoices.strategy)
        {
            case AUTO:
                if (robot.robotBase != null)
                {
                    autoCommand = auto;
                }
                break;

            case AUTO_V3:
                if (robot.robotBase != null)
                {
                    autoCommand = autoV3;
                }
                break;

            case PP_DRIVE:
                if (pathLoaded)
                {
                    autoCommand = pathAuto;
                }
                else
                {
                    robot.globalTracer.traceErr(moduleName, "There is no path to drive, see the error above.");
                }
                break;

            case PID_DRIVE:
                if (robot.robotBase != null)
                {
                    autoCommand = new CmdPidDrive(
                        moduleName + ".autoCommand", robot.robotBase.driveBase, robot.robotBase.pidDrive);
                    // X is forward, Y is left (the Dashboard X/Y drive distances follow the robot frame).
                    ((CmdPidDrive) autoCommand).setPath(
                        autoChoices.startDelay, autoChoices.drivePower, autoChoices.turnPower, null,
                        new TrcPose2d(autoChoices.xDriveDistance*12.0,
                                      autoChoices.yDriveDistance*12.0,
                                      autoChoices.turnAngle));
                }
                break;

            case TIMED_DRIVE:
                if (robot.robotBase != null)
                {
                    // Drive forward (X) for the drive time.
                    autoCommand = new CmdTimedDrive(
                        moduleName + ".autoCommand", robot.robotBase.driveBase, autoChoices.startDelay,
                        autoChoices.driveTime, autoChoices.drivePower, 0.0, 0.0);
                }
                break;

            case DO_NOTHING:
            default:
                break;
        }

        if (autoCommand != null)
        {
            autoCommand.start();
        }
    }   //startMode

    /**
     * This method is called when autonomous mode is about to end. Typically, you put code that will do clean
     * up here such as canceling unfinished autonomous command and disabling autonomous sensors and subsystems.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void stopMode(RunMode prevMode, RunMode nextMode)
    {
        //
        // Stop autonomous command.
        //
        if (autoCommand != null)
        {
            autoCommand.cancel();
        }
    }   //stopMode

    /**
     * This method is called periodically on the main robot thread. Typically, you put TeleOp control code here that
     * doesn't require frequent update For example, TeleOp joystick code or status display code can be put here since
     * human responses are considered slow.
     *
     * @param elapsedTime specifies the elapsed time since the mode started.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    @Override
    public void periodic(double elapsedTime, boolean slowPeriodicLoop)
    {
        // The autonomous command runs itself (TrcCommand) once started.
    }   //periodic

}   //class FrcAuto
