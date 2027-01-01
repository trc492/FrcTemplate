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

import org.wpilib.math.system.DCMotor;

import teamcode.subsystems.CrServoArm;
import teamcode.subsystems.DiffyMotorWrist;
import teamcode.subsystems.Elevator;
import teamcode.subsystems.MotorArm;
import teamcode.subsystems.Shooter;
import teamcode.subsystems.Shooter.PanTiltDrive;
import teamcode.subsystems.TelescopeArm;
import teamcode.subsystems.Turret;
import trclib.simulation.TrcSimMechanism;
import trclib.simulation.TrcSimulator;

/**
 * This class describes the mechanisms of this robot for simulation: what each motor moves, its inertia, friction and
 * hard stops. It is not used on the real robot. The drive base is described by its robot info. A motor that is not
 * listed here spins freely.
 */
public final class Simulation
{
    private static final DCMotor kraken             = DCMotor.getKrakenX60(1);
    // A continuous rotation servo: 3 Nm and 1 turn per second, here at 12 V.
    private static final DCMotor crServo            = new DCMotor(12.0, 3.0, 2.5, 0.2, 2.0*Math.PI, 1);
    // Estimated, not measured. Inertia is in kg*m^2, mass in kg and friction in volts.
    private static final double ARM_INERTIA         = 0.5;
    private static final double ARM_MASS            = 3.0;
    private static final double ARM_GRAVITY_CENTER  = 12.0;     // in inches from the axle
    private static final double CRSERVO_ARM_INERTIA = 0.02;
    private static final double CRSERVO_ARM_MASS    = 0.3;
    private static final double CRSERVO_ARM_GRAVITY_CENTER  = 6.0;
    private static final double TELESCOPE_MASS      = 3.0;
    private static final double TURRET_INERTIA      = 0.3;
    private static final double FLYWHEEL_INERTIA    = 0.002;
    private static final double HOOD_INERTIA        = 0.05;
    private static final double WRIST_INERTIA       = 0.002;
    private static final double ELEVATOR_MASS       = 5.0;
    private static final double FRICTION            = 0.2;
    // The upper hard stop is this far (in degrees or inches) outside of the software limit.
    private static final double STOP_MARGIN         = 2.0;

    /**
     * Constructor: Creates an instance of the object. It is private because this class only has static methods.
     */
    private Simulation()
    {
    }   //Simulation

    /**
     * This method adds the mechanisms of all subsystems to the simulation. It must be called before the subsystems
     * create their motors.
     */
    public static void addMechanisms()
    {
        // For each motor that moves something, call TrcSimulator.addMechanism with the name of the motor and what it
        // moves: TrcSimMechanism.createFlywheel, createRotary (turret), createElevator or createArm. The gear ratio is
        // for the encoder in use: if that is an absolute encoder wired to the motor controller, the gears are between
        // the motor and the encoder (DCMotor.withReduction).

        if (RobotParams.Preferences.useMotorArm)
        {
            double encRatio = MotorArm.Params.HAS_MOTOR_ABSOLUTE_ENCODER?
                360.0/MotorArm.Params.ABS_ENC_DEG_PER_ROTATION: MotorArm.Params.GEAR_RATIO;
            TrcSimulator.addMechanism(
                MotorArm.Params.PRIMARY_MOTOR_NAME,
                TrcSimMechanism.createArm(
                    kraken.withReduction(MotorArm.Params.GEAR_RATIO/encRatio), encRatio, ARM_INERTIA, ARM_MASS,
                    ARM_GRAVITY_CENTER,
                    MotorArm.Params.POS_OFFSET, MotorArm.Params.MAX_POS + STOP_MARGIN)
                .setFriction(FRICTION).setState(MotorArm.Params.POS_OFFSET, 0.0));
        }

        if (RobotParams.Preferences.useCrServoArm)
        {
            TrcSimulator.addMechanism(
                CrServoArm.Params.PRIMARY_MOTOR_NAME,
                TrcSimMechanism.createArm(
                    crServo, 1.0, CRSERVO_ARM_INERTIA, CRSERVO_ARM_MASS, CRSERVO_ARM_GRAVITY_CENTER,
                    CrServoArm.Params.MIN_POS, CrServoArm.Params.MAX_POS + STOP_MARGIN)
                .setFriction(FRICTION).setState(CrServoArm.Params.MIN_POS, 0.0));
        }

        if (RobotParams.Preferences.useTelescopeArm)
        {
            // The load of each joint doesn't depend on the position of the other one here.
            TrcSimulator.addMechanism(
                TelescopeArm.TelescopeParams.MOTOR_NAME,
                TrcSimMechanism.createElevator(
                    kraken, TelescopeArm.TelescopeParams.GEAR_RATIO, TELESCOPE_MASS,
                    TelescopeArm.TelescopeParams.DRUM_RADIUS, TelescopeArm.TelescopeParams.POS_OFFSET,
                    TelescopeArm.TelescopeParams.MAX_POS + STOP_MARGIN)
                .setFriction(FRICTION).setState(TelescopeArm.TelescopeParams.POS_OFFSET, 0.0));
            double encRatio = TelescopeArm.ElbowParams.HAS_MOTOR_ABSOLUTE_ENCODER?
                360.0/TelescopeArm.ElbowParams.ABS_ENC_DEG_PER_ROTATION: TelescopeArm.ElbowParams.GEAR_RATIO;
            TrcSimulator.addMechanism(
                TelescopeArm.ElbowParams.MOTOR_NAME,
                TrcSimMechanism.createArm(
                    kraken.withReduction(TelescopeArm.ElbowParams.GEAR_RATIO/encRatio), encRatio, ARM_INERTIA,
                    ARM_MASS, ARM_GRAVITY_CENTER,
                    TelescopeArm.ElbowParams.POS_OFFSET, TelescopeArm.ElbowParams.MAX_POS + STOP_MARGIN)
                .setFriction(FRICTION).setState(TelescopeArm.ElbowParams.POS_OFFSET, 0.0));
        }

        if (RobotParams.Preferences.useElevator)
        {
            TrcSimulator.addMechanism(
                Elevator.Params.PRIMARY_MOTOR_NAME,
                TrcSimMechanism.createElevator(
                    kraken, Elevator.Params.GEAR_RATIO, ELEVATOR_MASS, Elevator.Params.DRUM_RADIUS,
                    Elevator.Params.POS_OFFSET, Elevator.Params.MAX_POS + STOP_MARGIN)
                .setFriction(FRICTION).setState(Elevator.Params.POS_OFFSET, 0.0));
        }

        if (RobotParams.Preferences.useTurret)
        {
            double encRatio = Turret.Params.HAS_MOTOR_ABSOLUTE_ENCODER?
                360.0/Turret.Params.ABS_ENC_DEG_PER_ROTATION: Turret.Params.GEAR_RATIO;
            TrcSimulator.addMechanism(
                Turret.Params.MOTOR_NAME,
                TrcSimMechanism.createRotary(
                    kraken.withReduction(Turret.Params.GEAR_RATIO/encRatio), encRatio, TURRET_INERTIA,
                    Turret.Params.MIN_POS,
                    Turret.Params.MAX_POS + STOP_MARGIN)
                .setFriction(FRICTION));
        }

        if (RobotParams.Preferences.useShooter)
        {
            TrcSimulator.addMechanism(
                Shooter.ShootMotorParams.MOTOR1_NAME,
                TrcSimMechanism.createFlywheel(kraken, 1.0/Shooter.ShootMotorParams.GEAR_RATIO, FLYWHEEL_INERTIA)
                .setFriction(FRICTION));
            addRotary(
                Shooter.PanMotorParams.MOTOR_NAME, Shooter.PAN_DRIVE, Shooter.PanMotorParams.GEAR_RATIO,
                Shooter.PanMotorParams.ABS_ENC_DEG_PER_ROTATION, TURRET_INERTIA, Shooter.PanMotorParams.POS_OFFSET,
                Shooter.PanMotorParams.MAX_POS + STOP_MARGIN);
            addRotary(
                Shooter.TiltMotorParams.MOTOR_NAME, Shooter.TILT_DRIVE, Shooter.TiltMotorParams.GEAR_RATIO,
                Shooter.TiltMotorParams.ABS_ENC_DEG_PER_ROTATION, HOOD_INERTIA, Shooter.TiltMotorParams.POS_OFFSET,
                Shooter.TiltMotorParams.MAX_POS + STOP_MARGIN);
        }

        if (RobotParams.Preferences.useDiffyMotorWrist)
        {
            DCMotor motor = DiffyMotorWrist.Params.WRIST_DRIVE == DiffyMotorWrist.WristDrive.Motor? kraken: crServo;

            // Each motor moves half of the wrist. Its position is tilt + rotate (motor 1) or tilt - rotate (motor 2).
            TrcSimulator.addMechanism(
                DiffyMotorWrist.Params.MOTOR1_NAME,
                TrcSimMechanism.createRotary(motor, DiffyMotorWrist.Params.GEAR_RATIO, WRIST_INERTIA, null, null)
                .setFriction(FRICTION).setState(
                    DiffyMotorWrist.Params.START_TILT_POS + DiffyMotorWrist.Params.START_ROTATE_POS, 0.0));
            TrcSimulator.addMechanism(
                DiffyMotorWrist.Params.MOTOR2_NAME,
                TrcSimMechanism.createRotary(motor, DiffyMotorWrist.Params.GEAR_RATIO, WRIST_INERTIA, null, null)
                .setFriction(FRICTION).setState(
                    DiffyMotorWrist.Params.START_TILT_POS - DiffyMotorWrist.Params.START_ROTATE_POS, 0.0));
        }
    }   //addMechanisms

    /**
     * This method adds the turret or the hood of the shooter to the simulation.
     *
     * @param motorName specifies the name of the motor.
     * @param drive specifies what drives it and measures its angle.
     * @param gearRatio specifies the motor turns per turn of the mechanism.
     * @param degPerEncRotation specifies the degrees per turn of the absolute encoder.
     * @param inertia specifies the moment of inertia in kg*m^2.
     * @param minAngle specifies the angle of the lower hard stop in degrees.
     * @param maxAngle specifies the angle of the upper hard stop in degrees.
     */
    private static void addRotary(
        String motorName, PanTiltDrive drive, double gearRatio, double degPerEncRotation, double inertia,
        double minAngle, double maxAngle)
    {
        double motorRatio = drive == PanTiltDrive.CrServoAbsEncoder? 1.0: gearRatio;
        double encRatio = drive == PanTiltDrive.SparkMaxAbsEncoder? 360.0/degPerEncRotation: motorRatio;
        DCMotor motor = drive == PanTiltDrive.CrServoAbsEncoder? crServo: kraken;

        TrcSimulator.addMechanism(
            motorName,
            TrcSimMechanism.createRotary(motor.withReduction(motorRatio/encRatio), encRatio, inertia, minAngle,
            maxAngle)
            .setFriction(FRICTION));
    }   //addRotary

}   //class Simulation
