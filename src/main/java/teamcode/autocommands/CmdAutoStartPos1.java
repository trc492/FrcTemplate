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

package teamcode.autocommands;

import teamcode.FrcAuto.AutoChoices;
import teamcode.Robot;
import trclib.pathdrive.TrcPose2d;
import trclib.pathdrive.TrcPurePursuitDrive;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcStateMachine;
import trclib.timer.TrcTimer;

/**
 * This class implements a sample autonomous strategy from start position 1:
 * <ul>
 *   <li>The robot starts where the target is in front of it, preloaded with game elements, and shoots them
 *       (TaskAutoShoot).</li>
 *   <li>It drives to a game element on the ground and picks it up (TaskAutoPickup, by vision if the robot has it). If
 *       there is nothing to pick up, it tries the next place.</li>
 *   <li>It drives back to the start position and shoots it.</li>
 * </ul>
 * Every step has a timeout: if the robot is blocked or a sensor fails, it must go on and not wait forever.
 * CmdAutoStartPos1V3 is the same strategy written as a WPILib Commands v3 command.
 * <p>
 * Steps whose subsystem the robot doesn't have (no shooter, no intake) are skipped.
 */
public class CmdAutoStartPos1 extends TrcCommand
{
    private static final String moduleName = CmdAutoStartPos1.class.getSimpleName();
    // Where game elements may be, for the red alliance (adjusted for blue), in inches (see RobotParams.Game).
    private static final TrcPose2d[] RED_PICKUP_POSES =
    {
        new TrcPose2d(-200.0, 60.0, 0.0),
        new TrcPose2d(-200.0, 0.0, 0.0)
    };
    private static final int PRELOADED_ELEMENTS = 3;
    private static final double SHOOT_TIMEOUT = 5.0;    // in seconds
    private static final double DRIVE_TIMEOUT = 5.0;    // in seconds
    private static final double PICKUP_TIMEOUT = 2.0;   // in seconds

    private enum State
    {
        START,
        SCORE_PRELOAD,
        GOTO_PICKUP_POS,
        PICKUP_OBJECT,
        CHECK_PICKUP,
        GOTO_START_POS,
        SCORE_OBJECT,
        DONE
    }   //enum State

    private final Robot robot;
    private final AutoChoices autoChoices;
    private final TrcTimer timer;
    private final TrcEvent event;
    private final TrcStateMachine<State> sm;
    private TrcPose2d startPose = null;
    private int pickupIndex = 0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object for providing access to various global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdAutoStartPos1(Robot robot, AutoChoices autoChoices)
    {
        super(moduleName);
        this.robot = robot;
        this.autoChoices = autoChoices;

        timer = new TrcTimer(moduleName);
        event = new TrcEvent(moduleName);
        sm = new TrcStateMachine<>(moduleName);
    }   //CmdAutoStartPos1

    //
    // Implements the TrcCommand abstract methods.
    //

    /**
     * This method is called by start to set up the command to run from the beginning.
     */
    @Override
    protected void startCommand()
    {
        pickupIndex = 0;
        sm.start(State.START);
    }   //startCommand

    /**
     * This method is called when the command is completed or canceled to stop it.
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    @Override
    protected void stopCommand(boolean completed)
    {
        timer.cancel();
        sm.stop();
    }   //stopCommand

    /**
     * This method is called periodically on the main robot thread to run the command sequence.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of the robot mode.
     * @return true if the command sequence is completed, false otherwise.
     */
    @Override
    protected boolean runCmdTask(double elapsedTime)
    {
        State state = sm.checkReadyAndGetState();

        if (state == null)
        {
            robot.dashboard.displayPrintf(15, "State: disabled or waiting (nextState=" + sm.getNextState() + ")...");
        }
        else
        {
            robot.dashboard.displayPrintf(15, "State: " + state);
            robot.globalTracer.tracePreStateInfo(sm.toString(), state);
            switch (state)
            {
                case START:
                    // Robot has set the robot pose already, from vision or from the start position of the choices.
                    // Remember it to come back to it.
                    startPose = robot.robotBase.driveBase.getFieldPosition();
                    if (autoChoices.startDelay > 0.0)
                    {
                        robot.globalTracer.traceInfo(moduleName, "***** Do delay " + autoChoices.startDelay + "s.");
                        timer.set(autoChoices.startDelay, event);
                        sm.waitForEvents(State.SCORE_PRELOAD, event);
                    }
                    else
                    {
                        sm.setState(State.SCORE_PRELOAD);
                    }
                    break;

                case SCORE_PRELOAD:
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(null, event, PRELOADED_ELEMENTS, SHOOT_TIMEOUT);
                        sm.waitForEvents(State.GOTO_PICKUP_POS, event);
                    }
                    else
                    {
                        sm.setState(State.GOTO_PICKUP_POS);
                    }
                    break;

                case GOTO_PICKUP_POS:
                    if (robot.autoPickupTask != null && pickupIndex < RED_PICKUP_POSES.length)
                    {
                        robot.robotBase.purePursuitDrive.start(
                            new TrcPurePursuitDrive.PathParams()
                                .setCompletionEvent(event)
                                .setTimeout(DRIVE_TIMEOUT)
                                .setPath(
                                    false,
                                    robot.adjustPoseByAlliance(
                                        autoChoices.alliance, RED_PICKUP_POSES[pickupIndex])));
                        sm.waitForEvents(State.PICKUP_OBJECT, event);
                    }
                    else
                    {
                        sm.setState(State.DONE);
                    }
                    break;

                case PICKUP_OBJECT:
                    robot.autoPickupTask.autoPickup(
                        null, event, autoChoices.alliance, robot.vision != null);
                    sm.waitForEvents(State.CHECK_PICKUP, PICKUP_TIMEOUT, event);
                    break;

                case CHECK_PICKUP:
                    if (sm.isTimedout())
                    {
                        robot.globalTracer.traceInfo(moduleName, "***** Nothing to pick up.");
                        robot.autoPickupTask.cancel();
                    }

                    if (robot.intake.hasObject())
                    {
                        sm.setState(State.GOTO_START_POS);
                    }
                    else
                    {
                        // Try the next place.
                        pickupIndex++;
                        sm.setState(State.GOTO_PICKUP_POS);
                    }
                    break;

                case GOTO_START_POS:
                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setCompletionEvent(event)
                            .setTimeout(DRIVE_TIMEOUT)
                            .setPath(false, startPose));
                    sm.waitForEvents(State.SCORE_OBJECT, event);
                    break;

                case SCORE_OBJECT:
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(null, event, 1, SHOOT_TIMEOUT);
                        sm.waitForEvents(State.DONE, event);
                    }
                    else
                    {
                        sm.setState(State.DONE);
                    }
                    break;

                case DONE:
                default:
                    // We are done.
                    sm.stop();
                    break;
            }
            robot.globalTracer.tracePostStateInfo(
                sm.toString(), state, robot.robotBase.driveBase, robot.robotBase.pidDrive,
                robot.robotBase.purePursuitDrive, null);
        }

        return !sm.isEnabled();
    }   //runCmdTask

}   //class CmdAutoStartPos1
