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

package teamcode.autotasks;

import org.wpilib.driverstation.Alliance;

import frclib.vision.FrcPhotonVision.TargetInfo;
import teamcode.Robot;
import teamcode.vision.Vision.PipelineType;
import trclib.pathdrive.TrcPose2d;
import trclib.pathdrive.TrcPurePursuitDrive;
import trclib.robotcore.TrcAutoTask;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcOwnershipMgr;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements the auto pickup task: with vision, it finds a color blob of the alliance's color, drives to
 * it facing it while the intake runs, and finishes when the intake has it (or the drive ends); without vision, it just
 * runs the intake and the driver drives over the element.
 */
public class TaskAutoPickup extends TrcAutoTask<TaskAutoPickup.State>
{
    private static final String moduleName = TaskAutoPickup.class.getSimpleName();

    public enum State
    {
        START,
        FIND_OBJ,
        PICKUP_OBJ,
        DONE
    }   //enum State

    private static class TaskParams
    {
        Alliance alliance;
        boolean useVision;

        TaskParams(Alliance alliance, boolean useVision)
        {
            this.alliance = alliance;
            this.useVision = useVision;
        }   //TaskParams

        @Override
        public String toString()
        {
            return "alliance=" + alliance + ", useVision=" + useVision;
        }   //toString
    }   //class TaskParams

    private final Robot robot;
    private final TrcEvent pickupEvent;
    private final TrcEvent driveEvent;

    private TaskParams taskParams = null;
    private Double visionExpiredTime = null;
    private TrcPose2d targetPose = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object that contains all the necessary subsystems.
     */
    public TaskAutoPickup(Robot robot)
    {
        super(moduleName, TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
        this.robot = robot;
        this.pickupEvent = new TrcEvent(moduleName + ".pickupEvent");
        this.driveEvent = new TrcEvent(moduleName + ".driveEvent");
    }   //TaskAutoPickup

    /**
     * This method starts the auto-assist operation.
     *
     * @param owner specifies the owner to acquire subsystem ownerships, can be null if not requiring ownership.
     * @param completionEvent specifies the event to signal when done, can be null if none provided.
     * @param alliance specifies the alliance color for vision processing.
     * @param useVision specifies true to use Vision, false otherwise.
     */
    public void autoPickup(String owner, TrcEvent completionEvent, Alliance alliance, boolean useVision)
    {
        taskParams = new TaskParams(alliance, useVision);
        tracer.traceInfo(
            moduleName,
            "autoPickup(owner=" + owner + ", event=" + completionEvent + ", taskParams=(" + taskParams + "))");
        startAutoTask(owner, State.START, completionEvent);
    }   //autoPickup

    /**
     * This method returns the vision pipeline that finds the game element of the alliance.
     *
     * @return pipeline type.
     */
    private PipelineType getPipelineType()
    {
        return taskParams.alliance == Alliance.RED? PipelineType.RedBlob: PipelineType.BlueBlob;
    }   //getPipelineType

    //
    // Implement TrcAutoTask abstract methods.
    //

    /**
     * This method is called to acquire ownership of all subsystems involved in the auto task operation. This is
     * typically called before starting an auto task operation.
     *
     * @param owner specifies the owner to acquire the subsystem ownerships.
     * @return true if acquired all subsystems ownership, false otherwise. It releases all ownership if any acquire
     *         failed.
     */
    @Override
    protected boolean acquireSubsystemsOwnership(String owner)
    {
        boolean success = true;

        if (owner != null)
        {
            if (taskParams.useVision && robot.robotBase != null)
            {
                success = robot.robotBase.driveBase.acquireExclusiveAccess(owner);
            }

            success &= robot.intake.acquireExclusiveAccess(owner);
        }

        return success;
    }   //acquireSubsystemsOwnership

    /**
     * This method is called to release ownership of all subsystems involved in the auto task operation. This is
     * typically called if the auto task operation is completed or canceled.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     */
    @Override
    protected void releaseSubsystemsOwnership(String owner)
    {
        if (owner != null)
        {
            TrcOwnershipMgr ownershipMgr = TrcOwnershipMgr.getInstance();
            tracer.traceInfo(
                moduleName,
                "Releasing subsystem ownership on behalf of " + owner +
                "\n\tintake=" + ownershipMgr.getOwner(robot.intake) +
                (taskParams.useVision && robot.robotBase != null?
                    ("\n\tdriveBase=" + ownershipMgr.getOwner(robot.robotBase.driveBase)): ""));
            robot.intake.releaseExclusiveAccess(owner);
            if (taskParams.useVision && robot.robotBase != null)
            {
                robot.robotBase.driveBase.releaseExclusiveAccess(owner);
            }
        }
    }   //releaseSubsystemsOwnership

    /**
     * This method is called to stop all the subsystems. This is typically called if the auto task operation is
     * completed or canceled.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     */
    @Override
    protected void stopSubsystems(String owner)
    {
        tracer.traceInfo(moduleName, "Stopping subsystems.");
        robot.intake.cancel();
        if (taskParams.useVision && robot.robotBase != null)
        {
            robot.robotBase.cancel(owner);
        }
    }   //stopSubsystems

    /**
     * This method is called periodically to run the auto-assist task.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     * @param state specifies the current state of the task.
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode (e.g. Autonomous, TeleOp, Test).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false if running the fast loop on the main robot thread.
     */
    @Override
    protected void runTaskState(
        String owner, State state, TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        switch (state)
        {
            case START:
                targetPose = null;
                if (!taskParams.useVision)
                {
                    // Not using vision, just turn on intake and let the driver plow towards the object to pick it up
                    // manually.
                    tracer.traceInfo(moduleName, "***** Not using Vision, manual pickup.");
                    sm.setState(State.PICKUP_OBJ);
                }
                else if (robot.vision != null && robot.vision.cam1Vision != null)
                {
                    tracer.traceInfo(moduleName, "***** Using ColorBlob Vision.");
                    robot.vision.setCam1Pipeline(getPipelineType());
                    visionExpiredTime = null;
                    sm.setState(State.FIND_OBJ);
                }
                else
                {
                    tracer.traceInfo(moduleName, "***** Using ColorBlob Vision but Vision is not enabled.");
                    sm.setState(State.DONE);
                }
                break;

            case FIND_OBJ:
                // Use vision to find the alliance's game element, and drive to it.
                TargetInfo target = robot.vision.getBestDetectedColorBlob(getPipelineType(), null);
                if (target != null)
                {
                    // Turn to face it: the target pose angle is not the bearing.
                    TrcPose2d objPose = target.getTargetPose();
                    targetPose = objPose != null? new TrcPose2d(objPose.x, objPose.y, target.getTargetBearing()): null;
                    tracer.traceInfo(
                        moduleName, "***** Vision found object: objPose=" + targetPose);
                    sm.setState(State.PICKUP_OBJ);
                }
                else if (visionExpiredTime == null)
                {
                    // Can't find object, set a timeout and try again.
                    visionExpiredTime = TrcTimer.getCurrentTime() + 1.0;
                }
                else if (TrcTimer.getCurrentTime() >= visionExpiredTime)
                {
                    // Timed out, moving on.
                    tracer.traceInfo(moduleName, "***** No object found.");
                    if (robot.ledIndicator != null)
                    {
                        // Indicate we timed out and found nothing.
                        robot.ledIndicator.setPhotonDetectedObject(null, null);
                    }
                    sm.setState(State.DONE);
                }
                break;

            case PICKUP_OBJ:
                TrcEvent ppEvent = null;
                robot.intake.autoIntake(owner, pickupEvent, 0.0);
                tracer.traceInfo(moduleName, "***** AutoIntakeForward");
                if (targetPose != null && robot.robotBase != null)
                {
                    ppEvent = driveEvent;
                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setOwner(owner)
                            .setCompletionEvent(driveEvent)
                            .setPath(true, targetPose));
                    tracer.traceInfo(moduleName, "***** Drive to object at " + targetPose);
                }
                sm.waitForEvents(State.DONE, false, pickupEvent, ppEvent);
                break;

            case DONE:
            default:
                // Stop task.
                stopAutoTask(true);
                break;
        }
    }   //runTaskState

}   //class TaskAutoPickup
