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

package teamcode.autotasks;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;

import java.util.function.BooleanSupplier;

import teamcode.Robot;
import trclib.robotcore.TrcCoroutine;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcShooter;

/**
 * This class does the same as TaskAutoShoot, but written as a WPILib Commands v3 command instead of a state machine:
 * it turns on full target tracking, waits until the shooter is ready, shoots the elements, and restores the target
 * tracking it found. Each wait is what a state is in TaskAutoShoot.
 * <p>
 * The shooter, the aimer and the shoot sequencer are the same in both. They signal an event when they are done, and
 * the command waits for it.
 * </p>
 */
public class TaskAutoShootV3
{
    private static final String moduleName = TaskAutoShootV3.class.getSimpleName();

    private final Robot robot;
    private final TrcEvent event;
    private boolean active = false;
    private TrcShooter.TargetTrackingParams prevTrackingParams = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object that contains all the necessary subsystems.
     */
    public TaskAutoShootV3(Robot robot)
    {
        this.robot = robot;
        this.event = new TrcEvent(moduleName + ".event");
    }   //TaskAutoShootV3

    /**
     * This method creates a command that aims and shoots.
     *
     * @param owner specifies the owner to acquire the shooter, can be null if not requiring ownership. Commands v3
     *        only keeps other v3 commands away from the shooter. Ownership also stops the operator and our auto tasks.
     * @param elementsToShoot specifies the number of elements to shoot.
     * @param timeout specifies the timeout in seconds for the whole command.
     * @param aimTimeout specifies the max time in seconds to wait for pan/tilt to be on target before shooting anyway.
     * @param clearToShoot specifies the method that returns true when it may shoot, e.g. when the robot has arrived.
     *        Until then it only aims. Can be null if it may always shoot.
     * @return created command.
     */
    public Command autoShoot(
        String owner, int elementsToShoot, double timeout, double aimTimeout, BooleanSupplier clearToShoot)
    {
        return robot.shooterSubsystem.run(co ->
        {
            if (owner != null && !robot.shooter.acquireExclusiveAccess(owner))
            {
                robot.globalTracer.traceWarn(moduleName, "The shooter is used by somebody else.");
                return;
            }
            active = true;
            prevTrackingParams = robot.shooter.getTargetTrackingParams();

            // Full target tracking (a shooter without pan or tilt ignores them). It also aims while the robot drives.
            robot.shooter.enableTargetTracking(
                new TrcShooter.TargetTrackingParams(true, true, true), robot.shooterSubsystem.getAimer());
            if (clearToShoot != null)
            {
                co.waitUntil(clearToShoot);
            }

            // The ready event is signaled after the aim timeout even if pan/tilt never report on target.
            robot.shooter.monitorShooterReady(event, aimTimeout);
            TrcCoroutine.awaitEvent(co, event);

            if (!robot.shooter.shootMotor1.isVelocityOnTarget())
            {
                // The aim timed out but the flywheel isn't up to speed: don't shoot, wait for full ready.
                robot.shooter.monitorShooterReady(event, 0.0);
                TrcCoroutine.awaitEvent(co, event);
            }

            robot.globalTracer.traceInfo(moduleName, "Shoot " + elementsToShoot + " elements.");
            robot.shooterSubsystem.shoot(
                null, event, robot.shooterSubsystem.createShootRequest(elementsToShoot, 0.0));
            TrcCoroutine.awaitEvent(co, event);
        }).whenExited(() -> stop(owner)).named("AutoShoot").withTimeout(Seconds.of(timeout));
    }   //autoShoot

    /**
     * This method is called when the command ends in any way: done, timed out or canceled. This is the only place for
     * the clean up: after a cancel, nothing more of the command runs, not even a finally block.
     *
     * @param owner specifies the owner that acquired the shooter, can be null if none.
     */
    private void stop(String owner)
    {
        if (active)
        {
            active = false;
            robot.shooter.cancelShooterMonitor();
            robot.shooterSubsystem.cancelShootAction();
            if (prevTrackingParams == null)
            {
                robot.shooter.disableTargetTracking();
            }
            else
            {
                robot.shooter.enableTargetTracking(prevTrackingParams, robot.shooterSubsystem.getAimer());
            }
            robot.shooterSubsystem.stopFeeder();
            if (owner != null)
            {
                robot.shooter.releaseExclusiveAccess(owner);
            }
        }
    }   //stop

}   //class TaskAutoShootV3
