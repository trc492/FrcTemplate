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
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,g
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package teamcode;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.discrete.AnalogInput;
import org.wpilib.vision.camera.UsbCamera;
import org.wpilib.vision.stream.CameraServer;

import frclib.driverio.FrcDashboard;
import frclib.robotcore.FrcRobot;
import teamcode.autotasks.TaskAutoPickup;
import teamcode.autotasks.TaskAutoShoot;
import teamcode.gamepadprofiles.ProfileSelector;
import teamcode.indicators.LEDIndicator;
import teamcode.indicators.RumbleIndicator;
import teamcode.subsystems.CrServoArm;
import teamcode.subsystems.DiffyMotorWrist;
import teamcode.subsystems.DiffyServoWrist;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.Elevator;
import teamcode.subsystems.Intake;
import teamcode.subsystems.Latch;
import teamcode.subsystems.MotorArm;
import teamcode.subsystems.ServoClaw;
import teamcode.subsystems.ServoExtender;
import teamcode.subsystems.ServoWrist;
import teamcode.subsystems.Shooter;
import teamcode.subsystems.TelescopeArm;
import teamcode.subsystems.Turret;
import teamcode.vision.Vision;
import teamcode.vision.VisionLocalizer;
import trclib.driverio.TrcGamepad;
import trclib.motor.TrcMotor;
import trclib.motor.TrcServo;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcCANBus;
import trclib.robotcore.TrcField;
import trclib.simulation.TrcSimDriveBase;
import trclib.simulation.TrcSimulator;
import trclib.subsystem.TrcRollerIntake;
import trclib.subsystem.TrcServoClaw;
import trclib.subsystem.TrcShooter;
import trclib.subsystem.TrcSubsystem;
import trclib.vision.TrcVisionLocalizer;

/**
 * The Main class is configured to instantiate and automatically run this class,
 * and to call the functions corresponding to each mode, as described in the TrcRobot
 * documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main class to reflect the name change.
 */
public class Robot extends FrcRobot
{
    // Global objects.
    public static final String moduleName = Robot.class.getSimpleName();
    // Inputs.
    public TrcGamepad driverGamepad;
    public TrcGamepad operatorGamepad;
    // Sensors.
    public AnalogInput pressureSensor;
    // Robot Drive.
    public DriveBase robotDriveBase;
    // Miscellaneous hardware.
    public LEDIndicator ledIndicator;
    // Vision.
    public Vision vision;
    public VisionLocalizer visionLocalizer;
    // Hybrid mode objects.
    public Command m_autonomousCommand;
    // Other subsystems.
    public MotorArm motorArmSubsystem;
    public TrcMotor motorArm;
    public CrServoArm crServoArmSubsystem;
    public TrcMotor crServoArm;
    public TelescopeArm telescopeArm;
    public Elevator elevatorSubsystem;
    public TrcMotor elevator;
    public Turret turretSubsystem;
    public TrcMotor turret;
    public Intake intakeSubsystem;
    public TrcRollerIntake intake;
    public Shooter shooterSubsystem;
    public TrcShooter shooter;
    public DiffyServoWrist diffyServoWrist;
    public DiffyMotorWrist diffyMotorWrist;
    public ServoWrist servoWristSubsystem;
    public TrcServo servoWrist;
    public ServoExtender servoExtenderSubsystem;
    public TrcServo servoExtender;
    public ServoClaw servoClawSubsystem;
    public TrcServoClaw servoClaw;
    public Latch latchSubsystem;
    public TrcServo latch;
    // Auto Tasks.
    public TaskAutoShoot autoShootTask;
    public TaskAutoPickup autoPickupTask;
    // Selects the gamepad profiles, created by FrcTeleOp.
    public ProfileSelector profileSelector;
    // Null if there is no such gamepad.
    public RumbleIndicator driverRumble;
    public RumbleIndicator operatorRumble;

    /**
     * Constructor: Creates an instance of the object. It creates and initializes all robot hardware and subsystems.
     *
     * To create a new subsystem, follow the steps below:
     * 1. Create the new subsystem class.
     * 2. Add a switch in RobotParams.Preferences to enable/disable the subsystem.
     * 3. Create a public class variable for the new subsystem.
     * 4. Instantiate and initialize the new subsystem object in the constructor under the "Create other subsystems"
     *    section.
     * 5. Declare the button and analog actions of the subsystem (see TrcSubsystem) and register them with the buttons
     *    and sticks in gamepadprofiles/DefaultProfile.
     */
    @SuppressWarnings("unused")
    public Robot()
    {
        super(
            RobotParams.Preferences.robotType.toString(),
            new FrcRobot.Params()
                .setMirroredField(RobotParams.Game.mirroredField)
                // Vision localizes the robot while it is placed before a match (see FrcDisabled).
                .setOdometryInDisabled(true)
                .setLogsEnabled(RobotParams.Preferences.useTraceLog, RobotParams.Preferences.useDataLog)
                .setZeroCalOnStart(
                    () -> FrcDashboard.getInstance().getBoolean(
                        Dashboard.DBKEY_PREFERENCE_SUBSYSTEM_ZEROCAL, RobotParams.Preferences.zeroCalSubsystems)));
        // Must be done before creating any CAN device.
        TrcCANBus.setDefaultBusName(RobotParams.HwConfig.CANBUS_DEFAULT);
        // Must be done before using any field pose.
        TrcField.setField(RobotParams.Game.FIELD);

        // Publish the dashboard keys.
        new Dashboard();
        setTeamFolder(
            RobotParams.Robot.VOL_PATH, RobotParams.Robot.DEF_VOL_PATH, RobotParams.Robot.TEAM_FOLDER_NAME);
        // Create and initialize inputs.
        if (RobotParams.Preferences.hasDriverGameController)
        {
            driverGamepad = new TrcGamepad(
                "DriverController", RobotParams.HwConfig.XBOX_DRIVER_CONTROLLER);
            // Read the controls in the robot frame: stick up and left positive, left trigger turns left.
            driverGamepad.setLeftStickInverted(true, true);
            driverGamepad.setRightStickInverted(true, true);
            driverGamepad.setTriggerInverted(true);
        }

        if (RobotParams.Preferences.hasOperatorGameController)
        {
            operatorGamepad = new TrcGamepad(
                "OperatorController", RobotParams.HwConfig.XBOX_OPERATOR_CONTROLLER);
            operatorGamepad.setLeftStickInverted(true, true);
            operatorGamepad.setRightStickInverted(true, true);
        }

        // Create and initialize sensors.
        if (RobotParams.Preferences.usePressureSensor)
        {
            pressureSensor = new AnalogInput(RobotParams.HwConfig.AIN_PRESSURE_SENSOR);
        }

        // Describe what the motors move. Must be done before creating any motor.
        if (TrcSimulator.isHardwareSimulated())
        {
            Simulation.addMechanisms();
        }

        // Create and initialize RobotInfo. This must be done early because subsequent components may require it.
        robotDriveBase = new DriveBase(this);
        setRobotBase(robotDriveBase.getRobotInfo(), robotDriveBase.getRobotBase());

        // Create and initialize sensors and indicators.
        ledIndicator =
            RobotParams.Preferences.useLED && robotInfo.ledInfos != null? new LEDIndicator(robotInfo.ledInfos): null;

        // Create and initialize Vision subsystem.
        if (RobotParams.Preferences.useVision && robotInfo.camInfos != null)
        {
            vision = new Vision(this);

            if (RobotParams.Preferences.visionLocalizationEnabled && robotBase != null)
            {
                visionLocalizer = new VisionLocalizer(this);
            }

            if (RobotParams.Preferences.useStreamCamera)
            {
                UsbCamera camera = CameraServer.startAutomaticCapture("DriverDisplay", 0);
                camera.setResolution(160, 120);
                camera.setFPS(10);
            }
        }

        //
        // Create and initialize other subsystems.
        //

        // If robotType is VisionOnly, the robot controller is disconnected from the robot for testing vision.
        // In this case, we should not instantiate any robot hardware.
        if (RobotParams.Preferences.robotType != DriveBase.RobotType.VisionOnly)
        {
            if (RobotParams.Preferences.useSubsystems)
            {
                // Create subsystems.
                if (RobotParams.Preferences.useMotorArm)
                {
                    motorArmSubsystem = new MotorArm();
                    motorArm = motorArmSubsystem.getMotor();
                }

                if (RobotParams.Preferences.useCrServoArm)
                {
                    crServoArmSubsystem = new CrServoArm();
                    crServoArm = crServoArmSubsystem.getMotor();
                }

                if (RobotParams.Preferences.useTelescopeArm)
                {
                    telescopeArm = new TelescopeArm();
                }

                if (RobotParams.Preferences.useElevator)
                {
                    elevatorSubsystem = new Elevator();
                    elevator = elevatorSubsystem.getMotor();
                }

                if (RobotParams.Preferences.useTurret)
                {
                    turretSubsystem = new Turret();
                    turret = turretSubsystem.getMotor();
                }

                if (RobotParams.Preferences.useIntake)
                {
                    intakeSubsystem = new Intake(this);
                    intake = intakeSubsystem.getIntake();
                }

                if (RobotParams.Preferences.useShooter)
                {
                    shooterSubsystem = new Shooter(this);
                    shooter = shooterSubsystem.getShooter();
                }

                if (RobotParams.Preferences.useDiffyWrist)
                {
                    diffyServoWrist = new DiffyServoWrist();
                }

                if (RobotParams.Preferences.useDiffyMotorWrist)
                {
                    // The arm angle above horizontal, for the wrist's tilt gravity compensation (if it rides on it).
                    diffyMotorWrist = new DiffyMotorWrist(
                        motorArm != null? () -> motorArm.getPosition() - MotorArm.Params.HORIZONTAL_POS: null);
                    // With CR servos, the wrist must be in its start pose now.
                    diffyMotorWrist.syncPosition();
                }

                if (RobotParams.Preferences.useServoWrist)
                {
                    servoWristSubsystem = new ServoWrist();
                    servoWrist = servoWristSubsystem.getServo();
                }

                if (RobotParams.Preferences.useServoExtender)
                {
                    servoExtenderSubsystem = new ServoExtender();
                    servoExtender = servoExtenderSubsystem.getServo();
                }

                if (RobotParams.Preferences.useServoClaw)
                {
                    servoClawSubsystem = new ServoClaw();
                    servoClaw = servoClawSubsystem.getClaw();
                }

                if (RobotParams.Preferences.useLatch)
                {
                    latchSubsystem = new Latch();
                    latch = latchSubsystem.getServo();
                }

                TrcSubsystem.publishToDashboardAll();
                if (RobotParams.Preferences.testSubsystemName != null)
                {
                    TrcSubsystem.loadTuneParams(RobotParams.Preferences.testSubsystemName);
                }

                // Create autotasks.
                if (RobotParams.Preferences.useAutoShoot && shooter != null)
                {
                    autoShootTask = new TaskAutoShoot(this);
                }

                if (RobotParams.Preferences.useAutoPickup && intake != null)
                {
                    autoPickupTask = new TaskAutoPickup(this);
                }
            }
        }

        //
        // Create Robot Modes. This must be the last step.
        //
        setupRobotModes(new FrcTeleOp(this), new FrcAuto(this), new FrcTest(this), new FrcDisabled(this));
    }   //Robot

    /**
     * This method is called by robotStartMode for the season's start work.
     *
     * @param runMode specifies the robot mode that is about to start.
     * @param prevMode specifies the previous robot mode.
     */
    @SuppressWarnings("unused")
    @Override
    protected void onStartMode(RunMode runMode, RunMode prevMode)
    {
        if (runMode != RunMode.DISABLED_MODE)
        {
            if (FrcAuto.autoChoices.strategy == null)
            {
                // The choices were not submitted since the robot code started, use what the dashboard shows.
                globalTracer.traceWarn(moduleName, "Choices were not submitted, using the dashboard choices.");
                fetchDashboardChoices();
            }

            if (robotBase != null && runMode != RunMode.AUTO_MODE && RobotParams.Preferences.useGyroAssist)
            {
                robotBase.driveBase.setGyroAssistEnabled(robotBase.pidDrive.getTurnPidCtrl());
            }

            if (ledIndicator != null)
            {
                ledIndicator.reset();
            }

            if (runMode == RunMode.AUTO_MODE)
            {
                startAutoLocalization();
            }
            else if (visionLocalizer != null)
            {
                visionLocalizer.setLocalizationMode(TrcVisionLocalizer.LocalizationMode.Fused, false, false);
            }
        }
    }   //onStartMode

    /**
     * This method is called by robotStopMode for the season's stop work.
     *
     * @param runMode specifies the robot mode that has stopped.
     * @param nextMode specifies the next robot mode.
     */
    @Override
    protected void onStopMode(RunMode runMode, RunMode nextMode)
    {
        if (ledIndicator != null)
        {
            ledIndicator.reset();
        }
    }   //onStopMode

    /**
     * This method is called periodically in the specified run mode. This is typically used to execute periodic tasks
     * that's common to all run modes.
     *
     * @param runMode specifies the current run mode.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    @Override
    public void robotModePeriodic(RunMode runMode, boolean slowPeriodicLoop)
    {
        if (shooterSubsystem != null)
        {
            // Vision needs to know where a camera on the turret was when a frame was taken.
            shooterSubsystem.recordPanAngle();
        }

        Runtime runtime = Runtime.getRuntime();
        long usedMemoryMB = (runtime.totalMemory() - runtime.freeMemory()) / (1024 * 1024);
        dashboard.putNumber("Memory/UsedMB", usedMemoryMB);

        if (slowPeriodicLoop)
        {
            Dashboard.checkDashboardUpdateEnabled();
            if (dashboard.getBoolean(Dashboard.DBKEY_AUTO_CHOICES_SUBMIT, false))
            {
                fetchDashboardChoices();
                dashboard.displayPrintf(7, "%s", FrcAuto.autoChoices);
                dashboard.putBoolean(Dashboard.DBKEY_AUTO_CHOICES_SUBMIT, false);
            }
        }

        if (RobotParams.Preferences.hybridMode)
        {
            // Runs the Command Based Scheduler. This is responsible for polling buttons, adding newly-scheduled
            // commands, running already-scheduled commands, removing finished or interrupted commands, and running
            // subsystem periodic() methods.  This must be called from the robot's periodic block in order for anything
            // in the Command-based framework to work.
            CommandScheduler.getInstance().run();
        }
    }   //robotModePeriodic

    /**
     * This method reads the choices made on the dashboard. It is called when they are submitted, so time consuming work
     * that depends on them belongs here and not in the start of a robot mode.
     */
    private void fetchDashboardChoices()
    {
        FrcAuto.autoChoices.fetchChoices();
        ((FrcAuto) getAutoMode()).loadPath();
        profileSelector.fetchChoices();
        if (vision != null)
        {
            vision.fetchPipelines();
        }
    }   //fetchDashboardChoices

    /**
     * This method is called when Autonomous starts. If vision has localized the robot while it was placed on the field,
     * the robot keeps that pose. If not, it is assumed to be exactly at the start position of the autonomous choices.
     */
    private void startAutoLocalization()
    {
        if (robotBase != null && (visionLocalizer == null || !visionLocalizer.isLocalized()))
        {
            setRobotStartPosition(FrcAuto.autoChoices);
        }

        if (visionLocalizer != null)
        {
            // From here on, an autonomous path decides when to localize (see VisionLocalizer.setWaypointMode).
            visionLocalizer.stopContinuousLocalization();
        }
    }   //startAutoLocalization

    /**
     * This method sets the robot's starting position according to the autonomous choices.
     *
     * @param autoChoices specifies the autoChoices object to select the robot starting position.
     */
    public void setRobotStartPosition(FrcAuto.AutoChoices autoChoices)
    {
        TrcPose2d robotPose = adjustPoseByAlliance(
            autoChoices.alliance, RobotParams.Game.startPoses[autoChoices.startPos.value]);
        robotBase.driveBase.setFieldPosition(robotPose);
        globalTracer.traceInfo(moduleName, "Robot start position: " + robotPose);

        TrcSimDriveBase simDriveBase = TrcSimulator.getDriveBase();
        if (simDriveBase != null)
        {
            // In simulation, nobody puts the robot at its start position.
            simDriveBase.setPose(robotPose);
        }
    }   //setRobotStartPosition

    //
    // Getters for sensor data.
    //

    /**
     * This method returns the pressure value from the pressure sensor.
     *
     * @return pressure value.
     */
    public double getPressure()
    {
        return pressureSensor != null? (pressureSensor.getVoltage() - 0.5) * 50.0: 0.0;
    }   //getPressure

}   //class Robot
