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

package teamcode.gamepadprofiles;

import teamcode.FrcTest;
import teamcode.Robot;
import teamcode.subsystems.CrServoArm;
import teamcode.subsystems.DiffyMotorWrist;
import teamcode.subsystems.DiffyServoWrist;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.Elevator;
import teamcode.subsystems.Latch;
import teamcode.subsystems.MotorArm;
import teamcode.subsystems.ServoExtender;
import teamcode.subsystems.ServoWrist;
import teamcode.subsystems.Shooter;
import teamcode.subsystems.TelescopeArm;
import teamcode.subsystems.Turret;
import trclib.driverio.TrcGamepad;
import trclib.driverio.TrcGamepad.ButtonType;
import trclib.driverio.TrcGamepadProfile;
import trclib.subsystem.TrcSubsystem;
import trclib.subsystem.TrcSubsystem.TuneAction;

/**
 * This class creates the gamepad profiles for Test mode. They are copies of the profile of each driver and operator, so
 * buttons a test doesn't use work as in TeleOp. Their IDs are the ID of the copied profile plus one of the constants
 * below.
 */
public class TestModeProfile
{
    public static final String NO_STICKS = ".NoSticks";
    public static final String TUNE_SUBSYSTEM = ".TuneSubsystem";
    public static final String TUNE_SHOOT_TABLE = ".TuneShootTable";

    /**
     * Constructor: Creates an instance of the object. The profiles of the people must already be created.
     *
     * @param robot specifies the robot object.
     * @param test specifies the test mode object that does what the buttons ask for.
     */
    public TestModeProfile(Robot robot, FrcTest test)
    {
        if (robot.driverGamepad != null)
        {
            createDriverProfiles(robot.driverGamepad, robot.robotDriveBase);
        }

        if (robot.operatorGamepad != null)
        {
            createOperatorProfiles(robot.operatorGamepad, test);
        }
    }   //TestModeProfile

    /**
     * This method creates the test profiles for every driver.
     *
     * @param gamepad specifies the driver's gamepad.
     * @param driveBase specifies the drive base subsystem.
     */
    private void createDriverProfiles(TrcGamepad gamepad, DriveBase driveBase)
    {
        for (String driverId: gamepad.getProfileIds())
        {
            // The sticks must not fight with a test that drives the robot by itself.
            gamepad.createProfile(driverId + NO_STICKS, driverId)
                .registerAnalogControl(DriveBase.AnalogAction.DriveXYTurn)
                .registerAnalogControl(DriveBase.AnalogAction.DriveLeftRightWheels);
            // While the robot or a mechanism moves by itself for a tune item, any button stops it and does nothing
            // else.
            gamepad.createProfile(driverId + TUNE_SUBSYSTEM, driverId)
                .setAnyButtonHandler(
                    (button, pressed) ->
                        pressed && (driveBase.stopTuneDriving() || TrcSubsystem.stopCharacterization()));
        }
    }   //createDriverProfiles

    /**
     * This method creates the test profiles for every operator.
     *
     * @param gamepad specifies the operator's gamepad.
     * @param test specifies the test mode object.
     */
    private void createOperatorProfiles(TrcGamepad gamepad, FrcTest test)
    {
        for (String operatorId: gamepad.getProfileIds())
        {
            disableSticks(gamepad.createProfile(operatorId + NO_STICKS, operatorId));
            disableSticks(gamepad.createProfile(operatorId + TUNE_SUBSYSTEM, operatorId))
                .setAnyButtonHandler((button, pressed) -> pressed && TrcSubsystem.stopCharacterization())
                .registerButtonHandler(
                    ButtonType.Start, () -> test.tuneSubsystem(TuneAction.GoToTarget), test::loadTuneParams)
                .registerButtonHandler(ButtonType.DpadUp, () -> test.tuneSubsystem(TuneAction.NextTargetUp))
                .registerButtonHandler(ButtonType.DpadDown, () -> test.tuneSubsystem(TuneAction.NextTargetDown))
                .registerButtonHandler(ButtonType.Back, () -> test.tuneSubsystem(TuneAction.Stop));
            // The sticks still move the turret and hood, and the D-pad changes the flywheel velocity.
            gamepad.createProfile(operatorId + TUNE_SHOOT_TABLE, operatorId)
                .registerButtonHandler(ButtonType.A, test::shootTuneShot)
                .registerButtonHandler(ButtonType.B, test::aimTuneShot, test::stopTuneShot);
        }
    }   //createOperatorProfiles

    /**
     * This method makes the operator's sticks do nothing. Add the analog actions of every subsystem they move.
     *
     * @param profile specifies the profile.
     * @return the profile.
     */
    private TrcGamepadProfile disableSticks(TrcGamepadProfile profile)
    {
        return profile
            .registerAnalogControl(MotorArm.AnalogAction.Move, MotorArm.AnalogAction.ManualMove)
            .registerAnalogControl(CrServoArm.AnalogAction.Move, CrServoArm.AnalogAction.ManualMove)
            .registerAnalogControl(TelescopeArm.AnalogAction.Move, TelescopeArm.AnalogAction.ManualMove)
            .registerAnalogControl(Elevator.AnalogAction.Move, Elevator.AnalogAction.ManualMove)
            .registerAnalogControl(Turret.AnalogAction.Move, Turret.AnalogAction.ManualMove)
            .registerAnalogControl(Shooter.AnalogAction.Move, Shooter.AnalogAction.ManualMove)
            .registerAnalogControl(DiffyServoWrist.AnalogAction.Move)
            .registerAnalogControl(DiffyMotorWrist.AnalogAction.Move, DiffyMotorWrist.AnalogAction.ManualMove)
            .registerAnalogControl(ServoWrist.AnalogAction.Move)
            .registerAnalogControl(ServoExtender.AnalogAction.Move)
            .registerAnalogControl(Latch.AnalogAction.Move);
    }   //disableSticks

}   //class TestModeProfile
