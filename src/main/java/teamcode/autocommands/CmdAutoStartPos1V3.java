/*
 * Copyright (c) 2027 Titan Robotics Club (http://www.titanrobotics.com)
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

package teamcode.autocommands;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;

import teamcode.FrcAuto.AutoChoices;
import teamcode.Robot;
import teamcode.autotasks.TaskAutoShootV3;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcCoroutine;
import trclib.robotcore.TrcEvent;

/**
 * This class implements the autonomous strategy of CmdAutoStartPos1 as a WPILib Commands v3 command, so the two can be
 * compared. It shows what Commands v3 is good at, and that it works together with our state machines:
 * <ul>
 *   <li>The steps are in the order in which they happen. Each wait is what a state is in CmdAutoStartPos1.</li>
 *   <li>Two things at the same time (awaitAll): the shooter aims while the robot drives back, so it shoots as soon as
 *       the robot has arrived.</li>
 *   <li>A loop: if there is nothing to pick up at the first place, it tries the next one.</li>
 *   <li>Local variables (e.g. startPose) keep their value during a wait.</li>
 *   <li>Picking up is TaskAutoPickup, a state machine. It has decisions to make, and it is used in TeleOp too.</li>
 * </ul>
 * Steps whose subsystem the robot doesn't have (no shooter, no intake) are skipped.
 */
public class CmdAutoStartPos1V3
{
    private static final String moduleName = CmdAutoStartPos1V3.class.getSimpleName();
    // Where game elements may be, for the red alliance (adjusted for blue), in inches (see RobotParams.Game).
    private static final TrcPose2d[] RED_PICKUP_POSES =
    {
        new TrcPose2d(-200.0, 60.0, 0.0),
        new TrcPose2d(-200.0, 0.0, 0.0)
    };
    private static final int PRELOADED_ELEMENTS = 3;
    private static final double SHOOT_TIMEOUT = 5.0;    // in seconds
    private static final double AIM_TIMEOUT = 1.0;      // in seconds
    private static final double DRIVE_TIMEOUT = 5.0;    // in seconds
    private static final double PICKUP_TIMEOUT = 2.0;   // in seconds

    private final Robot robot;
    private final AutoChoices autoChoices;
    private final TaskAutoShootV3 autoShootTask;
    // One event for each thing that can happen at the same time.
    private final TrcEvent driveEvent;
    private final TrcEvent pickupEvent;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object for providing access to various global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdAutoStartPos1V3(Robot robot, AutoChoices autoChoices)
    {
        this.robot = robot;
        this.autoChoices = autoChoices;
        autoShootTask = robot.shooterSubsystem != null? new TaskAutoShootV3(robot): null;
        driveEvent = new TrcEvent(moduleName + ".driveEvent");
        pickupEvent = new TrcEvent(moduleName + ".pickupEvent");
    }   //CmdAutoStartPos1V3

    /**
     * This method creates the autonomous command. It can be run again.
     *
     * @return created command.
     */
    public Command createCommand()
    {
        return Command.noRequirements(this::run).named(moduleName);
    }   //createCommand

    /**
     * This method is the autonomous. Every await and wait pauses it here, and the rest of the robot keeps running.
     *
     * @param co specifies the coroutine of the command.
     */
    private void run(Coroutine co)
    {
        // Robot has set the robot pose already, from vision or from the start position of the choices.
        TrcPose2d startPose = robot.robotBase.driveBase.getFieldPosition();

        traceStep("Start delay");
        co.wait(Seconds.of(autoChoices.startDelay));

        if (autoShootTask != null)
        {
            traceStep("Score the preloaded elements");
            co.await(autoShootTask.autoShoot(null, PRELOADED_ELEMENTS, SHOOT_TIMEOUT, AIM_TIMEOUT, null));
        }

        if (robot.autoPickupTask == null) return;

        for (TrcPose2d pickupPose: RED_PICKUP_POSES)
        {
            traceStep("Go to pickup " + pickupPose);
            co.await(driveTo(robot.adjustPoseByAlliance(autoChoices.alliance, pickupPose)));

            traceStep("Pick up");
            if (!pickup(co)) continue;

            traceStep("Go back and score");
            if (autoShootTask != null)
            {
                // At the same time. The drive is first, so the path is active when autoShoot checks it.
                co.awaitAll(
                    driveTo(startPose),
                    autoShootTask.autoShoot(
                        null, 1, DRIVE_TIMEOUT + SHOOT_TIMEOUT, AIM_TIMEOUT,
                        () -> !robot.robotBase.purePursuitDrive.isActive()));
            }
            else
            {
                co.await(driveTo(startPose));
            }
            break;
        }
        traceStep("Done");
    }   //run

    /**
     * This method creates a command that drives to a pose. If it is canceled, the robot stops.
     *
     * @param pose specifies the field pose to drive to.
     * @return created command.
     */
    private Command driveTo(TrcPose2d pose)
    {
        return Command.noRequirements(co ->
        {
            robot.robotBase.purePursuitDrive.startPath(null, driveEvent, DRIVE_TIMEOUT, pose);
            TrcCoroutine.awaitEvent(co, driveEvent);
        }).whenExited(() -> robot.robotBase.purePursuitDrive.cancel(null)).named("DriveTo");
    }   //driveTo

    /**
     * This method runs the state machine of TaskAutoPickup and waits for it, but not longer than PICKUP_TIMEOUT.
     *
     * @param co specifies the coroutine of the command that calls this.
     * @return true if it picked up a game element, false otherwise.
     */
    private boolean pickup(Coroutine co)
    {
        robot.autoPickupTask.autoPickup(null, pickupEvent, autoChoices.alliance, robot.vision != null);
        if (!TrcCoroutine.awaitEvent(co, pickupEvent, PICKUP_TIMEOUT))
        {
            traceStep("Nothing to pick up");
            robot.autoPickupTask.cancel();
        }

        return robot.intake.hasObject();
    }   //pickup

    /**
     * This method shows the step on the dashboard and in the trace log. A state machine has the name of its state for
     * that, but nothing tells where a v3 command is waiting.
     *
     * @param step specifies the step that starts now.
     */
    private void traceStep(String step)
    {
        robot.dashboard.displayPrintf(15, "Step: " + step);
        robot.globalTracer.traceInfo(moduleName, ">>>>> " + step);
    }   //traceStep

}   //class CmdAutoStartPos1V3
