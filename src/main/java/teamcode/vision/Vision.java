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

import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.UnitConversions;

import java.util.Comparator;

import frclib.driverio.FrcChoiceMenu;
import frclib.driverio.FrcDashboard;
import frclib.vision.FrcPhotonVision;
import frclib.vision.FrcPhotonVision.TargetInfo;
import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.subsystems.Shooter;
import trclib.pathdrive.TrcPose2d;
import trclib.pathdrive.TrcPose3d;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcField;
import trclib.vision.TrcVision;

/**
 * This class creates the cameras of the robot and finds the game's objects with them. Each camera runs one PhotonVision
 * pipeline at a time, selected on the dashboard.
 */
public class Vision
{
    private static final String moduleName = Vision.class.getSimpleName();

    // Where a camera is on the robot (see TrcVision.CameraInfo.setCameraPose): X is forward, Y is left and Z is up in
    // inches from the robot center on the ground, then roll, pitch (positive down) and yaw (positive to the left) in
    // degrees.
    // Microsoft HD-3000 info, for testing vision without a robot.
    public static final TrcVision.CameraInfo hd3000CamInfo = new TrcVision.CameraInfo()
        .setCameraInfo("HD-3000", 1280, 720)
        .setCameraPose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    // Camera 1 info: looks forward and up.
    public static final TrcVision.CameraInfo cam1Info = new TrcVision.CameraInfo()
        .setCameraInfo("Cam1OV9782", 1280, 800)
        .setCameraPose(5.75, 0.25, 7.0, 0.0, -21.8346, 0.0);
    // Camera 2 info: looks backward and up.
    public static final TrcVision.CameraInfo cam2Info = new TrcVision.CameraInfo()
        .setCameraInfo("Cam2OV9782", 1280, 800)
        .setCameraPose(-1.563, 0.0, 41.374, 0.0, -9.1241, 180.0);

    /**
     * This enum specifies the PhotonVision pipelines. The value is the index of the pipeline in PhotonVision.
     */
    public enum PipelineType
    {
        AprilTag(0),
        RedBlob(1),
        BlueBlob(2);

        public final int pipelineIndex;
        PipelineType(int value)
        {
            pipelineIndex = value;
        }   //PipelineType
    }   //enum PipelineType

    private final TrcDbgTrace tracer;
    private final FrcDashboard dashboard;
    private final Robot robot;
    private final FrcChoiceMenu<PipelineType> cam1PipelineMenu;
    private final FrcChoiceMenu<PipelineType> cam2PipelineMenu;

    // Null if the robot doesn't have the camera.
    public final FrcPhotonVision cam1Vision;
    public final FrcPhotonVision cam2Vision;
    private PipelineType cam1Pipeline = null;
    private PipelineType cam2Pipeline = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object for accessing hardware.
     */
    public Vision(Robot robot)
    {
        this.tracer = new TrcDbgTrace();
        this.dashboard = FrcDashboard.getInstance();
        this.robot = robot;

        cam1PipelineMenu = createPipelineMenu(Dashboard.DBKEY_VISION_CAM1_PIPELINE);
        cam2PipelineMenu = createPipelineMenu(Dashboard.DBKEY_VISION_CAM2_PIPELINE);
        cam1Vision = createCamera(0);
        cam2Vision = createCamera(1);
        fetchPipelines();

        dashboard.addStatusUpdate(moduleName, this::updateStatus);
    }   //Vision

    /**
     * This method creates the dashboard menu that selects the pipeline of a camera.
     *
     * @param menuKey specifies the dashboard key of the menu.
     * @return created menu.
     */
    private FrcChoiceMenu<PipelineType> createPipelineMenu(String menuKey)
    {
        FrcChoiceMenu<PipelineType> menu = new FrcChoiceMenu<>(menuKey);

        menu.addChoice(PipelineType.AprilTag.name(), PipelineType.AprilTag, true, false);
        menu.addChoice(PipelineType.RedBlob.name(), PipelineType.RedBlob);
        menu.addChoice(PipelineType.BlueBlob.name(), PipelineType.BlueBlob, false, true);

        return menu;
    }   //createPipelineMenu

    /**
     * This method creates a camera of the robot info.
     *
     * @param index specifies the index of the camera in the robot info.
     * @return created camera, null if the robot doesn't have it.
     */
    private FrcPhotonVision createCamera(int index)
    {
        TrcVision.CameraInfo[] camInfos = robot.robotInfo.camInfos;
        FrcPhotonVision camera = null;

        if (index < camInfos.length && camInfos[index] != null)
        {
            tracer.traceInfo(moduleName, "Creating camera %d (%s).", index + 1, camInfos[index].camName);
            // The position of a camera that is fixed on the robot comes from the camera info.
            FrcPhotonVision.CameraLocation cameraLocation =
                index == 0 && Shooter.CAMERA_ON_TURRET && RobotParams.Preferences.useShooter?
                    timestamp -> getTurretCameraLocation(camInfos[index].camPose, timestamp): null;
            camera = new FrcPhotonVision(camInfos[index], this::getTargetGroundOffset, cameraLocation);
        }

        return camera;
    }   //createCamera

    /**
     * This method returns where the camera on the turret of the shooter was at the given time.
     *
     * @param camPose specifies the camera pose in the camera info, for what the turret doesn't change.
     * @param timestamp specifies the time the camera frame was taken in seconds.
     * @return robot to camera transform.
     */
    private Transform3d getTurretCameraLocation(TrcPose3d camPose, double timestamp)
    {
        // Vision is created before the shooter.
        TrcPose2d pose =
            robot.shooterSubsystem != null? robot.shooterSubsystem.getTurretCameraPose(timestamp): new TrcPose2d();

        return new Transform3d(
            new Pose3d(),
            new TrcPose3d(pose.x, pose.y, camPose.z, camPose.roll, camPose.pitch, pose.angle).toPose3d());
    }   //getTurretCameraLocation

    /**
     * This method sets the pipelines of both cameras to the ones selected on the dashboard.
     */
    public void fetchPipelines()
    {
        setCam1Pipeline(cam1PipelineMenu.getCurrentChoiceObject());
        setCam2Pipeline(cam2PipelineMenu.getCurrentChoiceObject());
    }   //fetchPipelines

    /**
     * This method sets the pipeline of camera 1. It does nothing if there is no such camera.
     *
     * @param pipelineType specifies the pipeline to activate in PhotonVision.
     */
    public void setCam1Pipeline(PipelineType pipelineType)
    {
        if (cam1Vision != null && pipelineType != cam1Pipeline)
        {
            cam1Pipeline = pipelineType;
            cam1Vision.setPipelineIndex(pipelineType.pipelineIndex);
            tracer.traceInfo(moduleName, "Camera 1 pipeline=" + pipelineType);
        }
    }   //setCam1Pipeline

    /**
     * This method sets the pipeline of camera 2. It does nothing if there is no such camera.
     *
     * @param pipelineType specifies the pipeline to activate in PhotonVision.
     */
    public void setCam2Pipeline(PipelineType pipelineType)
    {
        if (cam2Vision != null && pipelineType != cam2Pipeline)
        {
            cam2Pipeline = pipelineType;
            cam2Vision.setPipelineIndex(pipelineType.pipelineIndex);
            tracer.traceInfo(moduleName, "Camera 2 pipeline=" + pipelineType);
        }
    }   //setCam2Pipeline

    /**
     * This method returns the pipeline of camera 1.
     *
     * @return active pipeline, null if there is no such camera.
     */
    public PipelineType getCam1Pipeline()
    {
        return cam1Pipeline;
    }   //getCam1Pipeline

    /**
     * This method returns the pipeline of camera 2.
     *
     * @return active pipeline, null if there is no such camera.
     */
    public PipelineType getCam2Pipeline()
    {
        return cam2Pipeline;
    }   //getCam2Pipeline

    /**
     * This method returns the height of the detected target above the ground.
     *
     * @param object specifies the detected object.
     * @return target ground offset in inches, 0 for an object on the ground.
     */
    private double getTargetGroundOffset(Object object)
    {
        // It is null if the target isn't an AprilTag or the field doesn't have this tag.
        Pose3d aprilTagPose = TrcField.getAprilTagFieldPose3d(((PhotonTrackedTarget) object).getFiducialId());

        return aprilTagPose != null? UnitConversions.metersToInches(aprilTagPose.getZ()): 0.0;
    }   //getTargetGroundOffset

    /**
     * This method returns the best AprilTag detected by the cameras that are looking for AprilTags.
     *
     * @param comparator specifies the comparator for sorting the detected AprilTags, null to pick the closest one.
     * @param aprilTagIds specifies the AprilTag IDs to look for, none to detect any AprilTag.
     * @return best detected AprilTag, null if none.
     */
    public TargetInfo getBestDetectedAprilTag(Comparator<? super TargetInfo> comparator, int... aprilTagIds)
    {
        Comparator<? super TargetInfo> order =
            comparator != null? comparator: Comparator.comparingDouble(TargetInfo::getTargetDistance);
        TargetInfo aprilTag1 = cam1Pipeline == PipelineType.AprilTag?
            cam1Vision.getBestDetectedAprilTag(order, aprilTagIds): null;
        TargetInfo aprilTag2 = cam2Pipeline == PipelineType.AprilTag?
            cam2Vision.getBestDetectedAprilTag(order, aprilTagIds): null;
        TargetInfo aprilTag = getBest(order, aprilTag1, aprilTag2);

        if (robot.ledIndicator != null)
        {
            robot.ledIndicator.setPhotonDetectedObject(PipelineType.AprilTag, aprilTag);
        }

        return aprilTag;
    }   //getBestDetectedAprilTag

    /**
     * This method returns the best color blob detected by the cameras that are looking for this type.
     *
     * @param pipelineType specifies the pipeline type of the color blob.
     * @param comparator specifies the comparator for sorting the detected objects, null to pick the largest one.
     * @return best detected color blob, null if none.
     */
    public TargetInfo getBestDetectedColorBlob(PipelineType pipelineType, Comparator<? super TargetInfo> comparator)
    {
        Comparator<? super TargetInfo> order = comparator != null? comparator: this::compareAreas;
        TargetInfo blob1 = cam1Pipeline == pipelineType? cam1Vision.getBestDetectedTarget(order): null;
        TargetInfo blob2 = cam2Pipeline == pipelineType? cam2Vision.getBestDetectedTarget(order): null;
        TargetInfo blob = getBest(order, blob1, blob2);

        if (robot.ledIndicator != null)
        {
            robot.ledIndicator.setPhotonDetectedObject(pipelineType, blob);
        }

        return blob;
    }   //getBestDetectedColorBlob

    /**
     * This method returns the better one of two targets.
     *
     * @param order specifies the comparator, the better target is first.
     * @param target1 specifies the first target, can be null.
     * @param target2 specifies the second target, can be null.
     * @return better target, null if both are null.
     */
    private TargetInfo getBest(Comparator<? super TargetInfo> order, TargetInfo target1, TargetInfo target2)
    {
        return target1 == null? target2: target2 == null || order.compare(target1, target2) <= 0? target1: target2;
    }   //getBest

    /**
     * This method is called by the comparator to sort the detected objects in descending area of the target.
     *
     * @param t1 specifies the target 1 object.
     * @param t2 specifies the target 2 object.
     * @return positive value if target 2 area is greater than target 1, negative value if target 2 area is smaller
     *         than target 1, zero if areas are equal.
     */
    public int compareAreas(TargetInfo t1, TargetInfo t2)
    {
        return Double.compare(t2.target.getArea(), t1.target.getArea());
    }   //compareAreas

    /**
     * This method determines the closest AprilTag from the given robot pose.
     *
     * @param robotPose specifies the robot pose.
     * @return closest AprilTag pose, null if the field has no AprilTags.
     */
    public static TrcPose2d getClosestAprilTagPose(TrcPose2d robotPose)
    {
        TrcPose2d closestAprilTagPose = null;
        double minDistance = Double.MAX_VALUE;

        for (TrcPose2d aprilTagPose: RobotParams.Game.aprilTagFieldPoses)
        {
            double distance = aprilTagPose != null? robotPose.distanceTo(aprilTagPose): Double.MAX_VALUE;

            if (distance < minDistance)
            {
                minDistance = distance;
                closestAprilTagPose = aprilTagPose;
            }
        }

        return closestAprilTagPose != null? closestAprilTagPose.clone(): null;
    }   //getClosestAprilTagPose

    /**
     * This method updates the dashboard with vision status.
     *
     * @param lineNum specifies the starting line number to print the subsystem status.
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     * @return updated line number for the next subsystem to print.
     */
    public int updateStatus(int lineNum, boolean slowLoop)
    {
        if (slowLoop && dashboard.getBoolean(
                Dashboard.DBKEY_PREFERENCE_VISION_STATUS, RobotParams.Preferences.showVisionStatus))
        {
            lineNum = updateCameraStatus(lineNum, "Vision/Cam1", cam1Vision, cam1Pipeline);
            lineNum = updateCameraStatus(lineNum, "Vision/Cam2", cam2Vision, cam2Pipeline);
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method updates the dashboard with what a camera sees.
     *
     * @param lineNum specifies the line number to print the status.
     * @param key specifies the dashboard key of the camera.
     * @param camera specifies the camera, null if the robot doesn't have it.
     * @param pipelineType specifies the active pipeline of the camera.
     * @return next available line number.
     */
    private int updateCameraStatus(int lineNum, String key, FrcPhotonVision camera, PipelineType pipelineType)
    {
        if (camera != null)
        {
            TargetInfo target = pipelineType == PipelineType.AprilTag?
                camera.getBestDetectedAprilTag(null): camera.getBestDetectedTarget(this::compareAreas);

            if (target != null)
            {
                String msg = String.format(
                    "%s %s: targetPose=%s, robotPose=%s",
                    pipelineType, target.label, target.getTargetPose(), target.getRobotPose());
                dashboard.putString(key, msg);
                dashboard.displayPrintf(lineNum, "%s: %s", key, msg);
            }
            // Keep the line of a camera that sees nothing, so the lines don't jump.
            lineNum++;
        }

        return lineNum;
    }   //updateCameraStatus

}   //class Vision
