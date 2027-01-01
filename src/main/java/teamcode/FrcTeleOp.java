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

package teamcode;

import teamcode.gamepadprofiles.DefaultProfile;
import teamcode.gamepadprofiles.ProfileSelector;
import teamcode.gamepadprofiles.SampleProfile;
import teamcode.indicators.RumbleIndicator;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcRobot.RunMode;

/**
 * This class implements the code to run in TeleOp Mode.
 */
public class FrcTeleOp implements TrcRobot.RobotMode
{
    //
    // Global objects.
    //
    protected final Robot robot;
    private boolean endGameRumbled;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object to access all robot hardware and subsystems.
     */
    public FrcTeleOp(Robot robot)
    {
        //
        // Create and initialize global object.
        //
        this.robot = robot;
        // FrcTest extends this class, so this runs twice but the profiles are shared.
        if (robot.profileSelector == null)
        {
            new DefaultProfile(robot);
            new SampleProfile(robot);
            // The dashboard menus list the profiles created above.
            robot.profileSelector = new ProfileSelector(robot);
            if (robot.driverGamepad != null)
            {
                robot.driverRumble = new RumbleIndicator("DriverRumble", robot.driverGamepad);
            }
            if (robot.operatorGamepad != null)
            {
                robot.operatorRumble = new RumbleIndicator("OperatorRumble", robot.operatorGamepad);
            }
        }
    }   //FrcTeleOp

    //
    // Implements TrcRobot.RunMode interface.
    //

    /**
     * This method is called when the teleop mode is about to start. Typically, you put code that will prepare
     * the robot for start of teleop here such as enabling the gamepads and configuring subsystems.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void startMode(RunMode prevMode, RunMode nextMode)
    {
        endGameRumbled = false;
        //
        // Enabling the gamepads.
        //
        selectGamepadProfiles();
        robot.profileSelector.setControlsEnabled(true);

        if (RobotParams.Preferences.hybridMode)
        {
            // This makes sure that the autonomous stops running when
            // teleop starts running. If you want the autonomous to
            // continue until interrupted by another command, remove
            // this line or comment it out.
            if (robot.m_autonomousCommand != null)
            {
                robot.m_autonomousCommand.cancel();
            }
        }
    }   //startMode

    /**
     * This method is called when teleop mode is about to end. Typically, you put code that will do clean
     * up here such as disabling the gamepads and other subsystems.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void stopMode(RunMode prevMode, RunMode nextMode)
    {
        //
        // Disabling the gamepads.
        //
        robot.profileSelector.setControlsEnabled(false);
        if (robot.driverRumble != null) robot.driverRumble.reset();
        if (robot.operatorRumble != null) robot.operatorRumble.reset();
    }   //stopMode

    /**
     * This method is called periodically on the main robot thread. Typically, you put TeleOp control code here that
     * doesn't require frequent update. What the gamepads do is in the gamepadprofiles folder, it doesn't need code
     * here.
     *
     * @param elapsedTime specifies the elapsed time since the mode started.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    @Override
    public void periodic(double elapsedTime, boolean slowPeriodicLoop)
    {
        if (slowPeriodicLoop && !endGameRumbled &&
            elapsedTime >= RobotParams.Game.TELEOP_PERIOD - RobotParams.Game.ENDGAME_THRESHOLD)
        {
            endGameRumbled = true;
            if (robot.dashboard.getBoolean(
                    Dashboard.DBKEY_PREFERENCE_USE_RUMBLE, RobotParams.Preferences.useRumble))
            {
                if (robot.driverRumble != null) robot.driverRumble.play(RumbleIndicator.END_GAME);
                if (robot.operatorRumble != null) robot.operatorRumble.play(RumbleIndicator.END_GAME);
            }
        }
    }   //periodic

    /**
     * This method selects the gamepad profiles when the mode starts.
     */
    protected void selectGamepadProfiles()
    {
        robot.profileSelector.selectProfiles(
            robot.profileSelector.getDriverId(), robot.profileSelector.getOperatorId());
    }   //selectGamepadProfiles

}   //class FrcTeleOp
