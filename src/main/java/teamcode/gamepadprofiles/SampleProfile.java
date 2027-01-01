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

import teamcode.Robot;
import teamcode.subsystems.DriveBase;
import trclib.driverio.TrcGamepad.AnalogType;
import trclib.driverio.TrcGamepad.ButtonType;

/**
 * This class is an example of the gamepad profile of one person, a driver. It is the default driver profile except for
 * what is registered here. Copy it for each person and rename it, see DefaultProfile for the steps.
 */
public class SampleProfile
{
    public static final String ID = "Sample";

    /**
     * Constructor: Creates an instance of the object. DefaultProfile must already be created.
     *
     * @param robot specifies the robot object.
     */
    public SampleProfile(Robot robot)
    {
        if (robot.driverGamepad != null)
        {
            robot.driverGamepad.createProfile(ID, DefaultProfile.ID)
                // Right stick moves the robot, left stick turns it.
                .registerAnalogControl(
                    DriveBase.AnalogAction.DriveXYTurn, AnalogType.RightStickY, AnalogType.RightStickX,
                    AnalogType.LeftStickX)
                // Hold the left trigger to drive slowly. The right bumper does nothing.
                .registerHoldAction(ButtonType.LeftTriggerButton, DriveBase.ButtonAction.SetSlowDrive)
                .registerButtonHandler(ButtonType.RightBumper, null);
        }
    }   //SampleProfile

}   //class SampleProfile
