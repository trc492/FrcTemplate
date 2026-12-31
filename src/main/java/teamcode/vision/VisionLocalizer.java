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

package teamcode.vision;

import java.util.function.Supplier;

import frclib.vision.FrcPhotonVision;
import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.indicators.LEDIndicator;
import trclib.vision.TrcVisionLocalizer;

/**
 * This class localizes the robot by vision. It has the season specific parts: which cameras to use, when their poses
 * can be trusted and what to show when they see AprilTags. TrcVisionLocalizer does the rest. If a camera is on a
 * mechanism that moves relative to the robot (e.g. a turret), either give FrcPhotonVision a method that returns where
 * the camera was at frame time, or set a robot pose converter and a camera still check on TrcVisionLocalizer.
 */
public class VisionLocalizer
{
    private final String moduleName = getClass().getSimpleName();

    private final Robot robot;
    private final TrcVisionLocalizer trcVisionLocalizer;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object for accessing drive base odometry and vision.
     */
    public VisionLocalizer(Robot robot)
    {
        this.robot = robot;
        trcVisionLocalizer = new TrcVisionLocalizer(
            moduleName, robot.robotBase.driveBase,
            new TrcVisionLocalizer.Params()
                .setVisionPoseSource(
                    getVisionPoseSource(robot.vision.cam1Vision, robot.vision::getCam1Pipeline),
                    getVisionPoseSource(robot.vision.cam2Vision, robot.vision::getCam2Pipeline))
                .setVisionStatusCallback(this::visionStatusCallback));
    }   //VisionLocalizer

    /**
     * This method sets the localization mode.
     *
     * @param localizationMode specifies the localization mode.
     * @param positionOnly specifies true to localize robot position only (not heading), false otherwise.
     * @param stabilityCheck specifies true to wait until the robot is still (e.g. it is placed before a match), false
     *        to localize while it is driving.
     */
    public void setLocalizationMode(
        TrcVisionLocalizer.LocalizationMode localizationMode, boolean positionOnly, boolean stabilityCheck)
    {
        trcVisionLocalizer.setLocalizationMode(localizationMode, positionOnly, stabilityCheck);
    }   //setLocalizationMode

    /**
     * This method sets the localization mode at a waypoint of an autonomous path. The robot is localized once at each
     * waypoint, because it would jitter if its pose changed all along the path. When the path is done, vision is
     * blended with odometry again.
     *
     * @param waypointIndex specifies the index of the waypoint, -1 if the path is done.
     */
    public void setWaypointMode(int waypointIndex)
    {
        setLocalizationMode(
            waypointIndex == -1?
                TrcVisionLocalizer.LocalizationMode.Fused: TrcVisionLocalizer.LocalizationMode.OneShot,
            false, false);
    }   //setWaypointMode

    /**
     * This method checks if vision has localized the robot since the localization mode was last set.
     *
     * @return true if the robot has been localized, false otherwise.
     */
    public boolean isLocalized()
    {
        return trcVisionLocalizer.isLocalized();
    }   //isLocalized

    /**
     * This method ends the pre-match Continuous localization when the match starts: it keeps the last stable pose,
     * or switches to OneShot if there was none.
     */
    public void stopContinuousLocalization()
    {
        trcVisionLocalizer.stopContinuousLocalization();
    }   //stopContinuousLocalization

    /**
     * This method returns the method to get the robot field pose from a camera. The camera has a pose only while it is
     * looking for AprilTags.
     *
     * @param camera specifies the camera, null if it is not used.
     * @param pipelineSupplier specifies the method to get the active pipeline of the camera.
     * @return method to get the vision pose, which returns null if there is none.
     */
    private Supplier<TrcVisionLocalizer.VisionPose> getVisionPoseSource(
        FrcPhotonVision camera, Supplier<Vision.PipelineType> pipelineSupplier)
    {
        return () ->
            camera != null && pipelineSupplier.get() == Vision.PipelineType.AprilTag &&
            robot.dashboard.getBoolean(
                Dashboard.DBKEY_VISION_RELOCALIZE, RobotParams.Preferences.visionLocalizationEnabled)?
                camera.getVisionPose(): null;
    }   //getVisionPoseSource

    /**
     * This method is called when the cameras start or stop seeing AprilTags.
     *
     * @param seen specifies true if they see AprilTags, false if not.
     */
    private void visionStatusCallback(boolean seen)
    {
        if (robot.ledIndicator != null)
        {
            robot.ledIndicator.setStatusPatternState(LEDIndicator.APRILTAG_FOUND, seen);
        }
    }   //visionStatusCallback

}   //class VisionLocalizer
