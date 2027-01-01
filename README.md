## Welcome!
This repository is the template for the FRC robot code of Titan Robotics Club (Team 492). It is a WPILib GradleRIO project with the addition of our Titan Robotics Framework Library (TrcLib and FrcLib). The library is added as git submodules so that it can be managed independently. Therefore, you can pick up the latest changes of our Framework Library without affecting your robot code. It serves as a clean starting point for a new season. Any team is welcome to use it. This template also contains basic team code that implements a swerve drive base with teleop control (mecanum and differential drive bases are included too). It allows you to run a simple robot in TeleOp almost right out of the box. In addition, it includes autonomous infrastructure code that uses our FrcChoiceMenu for selecting autonomous strategies and other autonomous options on the dashboard. This allows you to write only one autonomous to handle many permutations. For example, one autonomous can handle both red and blue alliances. The template also provides a rich set of Tests for diagnosing robot hardware and for tuning, and a simulator that runs the whole robot program on your computer without a robot.

Two other files are worth reading:
- [ARCHITECTURE.md](ARCHITECTURE.md) explains how the code works.
- [CLAUDE.md](CLAUDE.md) has our coding principles. Claude reads it too.

## Getting Started
### What You Need
* WPILib, installed with its installer. It brings Visual Studio Code and the right version of Java. Install the version that this project uses: see `projectVersion` in `.wpilib/wpilib_preferences.json`.
* A GitHub account and [GitHub Desktop](https://desktop.github.com). If you are more familiar with other similar tools, feel free to use them instead.
* An Internet connection for the first build because it downloads Gradle and the vendor libraries.

### Get the Code
One person of your team creates your team's repository from this template:
1. On a web browser, sign in to GitHub and enter the URL https://github.com/trc492/FrcTemplate.
2. Click the "Use this template" button near the upper right corner of the web page and select "Create a new repository".
3. Type in a name for the repository (e.g. the name of the season) and select whether the repository is public or private. If your team has its own GitHub organization, select it as the owner. Otherwise, the repository belongs to your account.
4. Click "Create repository".

Then everybody on your team gets the code from your team's repository:
1. On GitHub Desktop, click File->Clone repository..., select your team's repository and type in the path on the computer where you want to clone the repository to. This also gets our library.
2. Start the VS Code that came with WPILib, click File->Open Folder... and select the folder of the repository.
3. Press Ctrl+Shift+P and select "WPILib: Build Robot Code" to check if it compiles.

Congratulations! You now have the code on your computer. You can browse around `src/main/java/teamcode`, or jump right in and start modifying the code.

### Customize Your Robot Code
Your repository starts as an exact copy of the template. The first goal is to get your drive base running. One person of your team does the following steps once, then commits and pushes the changes with GitHub Desktop:
1. **Team number**: In VS Code, press Ctrl+Shift+P, select "WPILib: Set Team Number" and type in your team number.
2. **README.md**: Replace the content of this file with a description of your robot. The instructions you are reading are always available in the [template](https://github.com/trc492/FrcTemplate).
3. **Preferences**: In RobotParams.java, the class `Preferences` turns the features of the robot on or off. To start, you only need these and can leave the others alone:
   * `robotType`: the type of your drive base (`SwerveRobot`, `MecanumRobot` or `DifferentialRobot`).
   * `useDriveBase`: set it to true. It is off in the template, so the robot doesn't move before you have configured it.
4. **Drive base hardware**: In RobotParams.java, the class `HwConfig` has the CAN IDs and the CAN bus names. Change the ones of the drive base and the gyro (Pigeon 2) to match your robot.

Then continue with [TeleOp Driving a Swerve Robot](#teleop-driving-a-swerve-robot-right-out-of-the-box) to set up and check the drive base. The rest can wait until your robot drives. When the game of the season is announced, update the class `Game` in RobotParams.java with the field and the starting positions of the robot.

### Working with GitHub Desktop Every Day
* **Before you start**, click "Fetch origin", then "Pull origin" if it shows up. This gets the changes other people have made.
* **Work on your own branch**: click Branch->New branch....
* **When something works**, check the list of changed files, type in a summary, click "Commit" and then "Push origin".
* **Try not to change our library files** (the folders `trclib`, `frclib` and `trclibsim`). You can change them on your own computer, but you can't push the changes to our repositories, so the other members of your team won't get them. If a library folder shows up in the list of changed files, uncheck it before you commit.
* **If you must change the library** because you found a bug or added a new feature, please let us know so that everybody gets it. Open an issue (see [Questions](#questions)) and tell us about the bug or the change. If you are familiar with GitHub, you can also fork the repository of the library ([trclib](https://github.com/trc492/trclib) or [frclib](https://github.com/trc492/frclib)) and send us a pull request.

### TeleOp Driving a Swerve Robot Right Out Of The Box
Since this template already contains code for a swerve drive base, it takes few modifications to make it work with your robot. The template assumes TalonFX drive and steer motors, CANcoders and a Pigeon 2.
* If you have not done it yet, do the steps in [Customize Your Robot Code](#customize-your-robot-code).
* In subsystems/DriveBase.java, update `SwerveRobotInfo`: the wheel diameter, the gear ratios, the dimensions of the robot and the maximum velocities. If your hardware is different, change the motor, encoder and IMU types there too.
* Connect to the robot, press Ctrl+Shift+P and select "WPILib: Deploy Robot Code".
* Open the dashboard (Elastic) and load the layout file `elastic-layout.json`.

**Put the robot on its side or on a stand so that the wheels can spin freely.** Then check the wheels:
1. **Calibrate the steering zeros.** The robot must know the readings of the steer encoders when all wheels point straight forward.
   * On the dashboard, select the test "Tune Subsystem" and type in `DriveBase.SteerZero` as the subsystem name.
   * On the Driver Station, select the Utility op mode "Test" and enable the robot.
   * On the operator gamepad, hold the left bumper and press Start. This prepares the calibration: it turns off the steer motors so that you can turn the wheels.
   * Point all wheels straight forward. Your eyes are not accurate enough, so hold a long straight bar (e.g. an aluminum tube) against the sides of the front and back wheels and line them up with it. Do it on both sides of the robot.
   * Check the bevel gears (the big gears on one side of the wheels). A wheel that is turned around by 180 degrees also looks straight, but it drives backward. So decide on which side the bevel gear of each wheel has to be, write it down, and do it the same way every time you calibrate.
   * Take the bar away and press Start. This starts the calibration. Don't touch the wheels while it reads the steer encoders, which takes about one second. Then it saves the zeros on the robot by itself, and the dashboard shows that it is done. You only have to do it again if a steer encoder was moved or replaced.
2. **Check the direction of the drive motors.** Disable the robot, select the test "Drive Motors Test" and enable it again. It runs each drive wheel for 5 seconds: Front Left, Front Right, Back Left and Back Right. Each one should turn as if the robot drives forward. If a wheel turns the wrong way, check its bevel gear first. If it is on the wrong side, calibrate the steering zeros again. If it is right, invert the motor. In DriveBase.java, the last parameter of `setDriveMotorInfo` is an array with one value for each of the four drive motors, in the order above: true inverts the direction of the motor, false doesn't.

That's it. Put the robot on the floor, select the op mode "TeleOp" and enable it. The driver gamepad does the following:

| Control | What it does |
| --- | --- |
| Left stick | Drives the robot in any direction |
| Right stick | Turns the robot |
| Right bumper (hold) | Drives slowly for delicate movements |
| B | Makes the direction the robot is facing the new "forward" for field oriented driving |
| D-pad | Turns the robot to face forward, backward, left or right on the field, as seen by the driver |
| Left bumper + B | Switches between field oriented and robot oriented driving |
| Left bumper + X | Turns the wheels into an X so that the robot is hard to push |
| Back | Cancels everything the robot is doing by itself |

TeleOp starts with field oriented driving: pushing the stick forward always drives the robot away from the driver, no matter which way the robot is facing. To change what the buttons do, see gamepadprofiles/DefaultProfile.java. Each driver can have their own profile.

### Making Drive Base Odometry Work
Odometry keeps track of where the robot is on the field. It uses the encoders of the drive and steer motors for the distance and the gyro for the heading. Our library uses the coordinate system of WPILib:
* **Robot:** X is forward, Y is left and angles are counter-clockwise positive.
* **Field:** the origin is the center of the field and X points toward the blue alliance wall. A driver of the red alliance looks along X.
* Distances are in inches, angles are in degrees.

The odometry is only as good as the inches the robot travels per motor rotation. DriveBase.java calculates it from the wheel diameter and the gear ratio. Get the gear ratio from the manufacturer. The wheel diameter changes when the wheel wears down, so calibrate it on the floor of the field:
1. Make sure there is enough space in front of the robot. On the dashboard, select the test "X Timed Drive" and enter a low drive power (e.g. 0.2) and a drive time in seconds.
2. Mark the position of the robot, then run the test. The robot drives straight forward and shows its `RobotPose` on the dashboard.
3. Measure the distance it has really traveled. A longer distance gives a better result (at least 6 to 8 feet).
4. Calculate `newDiameter = oldDiameter * actualDistance / reportedDistance` and update `DRIVE_WHEEL_DIAMETER`.
5. Repeat until the reported distance is close enough to the actual distance.

### Creating Subsystems
Once the drive base works, the next step is to create the subsystems of the robot, such as an elevator, arm, intake or shooter. Each subsystem is its own class that contains everything about its hardware. The steps below create an elevator with one motor. To create another subsystem, do the same with other names and numbers.
1. Create a Java class in the `subsystems` folder (e.g. Elevator.java). It extends `TrcSubsystem`, which calls its methods when they are needed. The numbers in `Params` describe the mechanism. Javadoc and the license header are left out here to keep the example short, please write them in your code.
   ```java
   package teamcode.subsystems;

   import frclib.motor.FrcMotorActuator;
   import frclib.motor.FrcMotorActuator.MotorType;
   import teamcode.RobotParams;
   import trclib.command.CmdMechanismCharacterization;
   import trclib.motor.TrcMotor;
   import trclib.robotcore.TrcDataLog;
   import trclib.robotcore.TrcEvent;
   import trclib.subsystem.TrcSubsystem;

   public class Elevator extends TrcSubsystem<Elevator.ButtonAction, Elevator.AnalogAction>
   {
       // What gamepad buttons can do with the elevator.
       public enum ButtonAction
       {
           PresetUp,
           PresetDown
       }   //enum ButtonAction

       // What sticks and triggers can do with the elevator.
       public enum AnalogAction
       {
           // Input: power, positive is up. Uses PID control: it stops at the ends of the position range and holds
           // the position when the stick is released.
           Move,
           // Same as Move without PID control.
           ManualMove
       }   //enum AnalogAction

       public static final String SUBSYSTEM_NAME = "Elevator";
       private static final boolean NEED_ZERO_CAL = true;

       public static final class Params
       {
           public static final String MOTOR_NAME           = SUBSYSTEM_NAME + ".motor";
           public static final MotorType MOTOR_TYPE        = MotorType.CanTalonFx;
           public static final boolean MOTOR_INVERTED      = false;
           // Optional: a switch at the lower end, connected to a digital input. Zero calibration stops there.
           public static final boolean HAS_LOWER_LIMIT_SWITCH      = false;
           public static final String LOWER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".lowerLimit";
           public static final boolean LOWER_LIMIT_SWITCH_INVERTED = false;
           // Heights are in inches from the floor.
           public static final double GEAR_RATIO           = 10.0;
           public static final double DRUM_RADIUS          = 1.0;
           public static final double INCHES_PER_ROTATION  = 2.0*Math.PI*DRUM_RADIUS/GEAR_RATIO;
           public static final double MIN_POS              = 10.0;
           public static final double MAX_POS              = 40.0;
           public static final double PRESET_TOLERANCE     = 1.0;
           public static final double[] POS_PRESETS        = {MIN_POS, 20.0, 30.0, MAX_POS};
           // PID control, tolerance in inches.
           public static final double KP                   = 2.0;
           public static final double KI                   = 0.0;
           public static final double KD                   = 0.0;
           public static final double TOLERANCE            = 0.5;
           // Applies with and without PID control: full power of a strong motor can damage the mechanism.
           public static final double POWER_LIMIT          = 0.5;
           // Zero calibration: move down slowly until the limit switch or, if there is none, until the motor stalls.
           public static final double ZERO_CAL_POWER       = -0.1;
           public static final double ZERO_CAL_TIMEOUT     = 5.0;
           public static final double STALL_MIN_POWER      = 0.9*Math.abs(ZERO_CAL_POWER);
           public static final double STALL_TOLERANCE      = 0.05;
           public static final double STALL_TIMEOUT        = 0.2;
       }   //class Params

       private final TrcMotor motor;
       private double prevMovePower = 0.0;
       private double prevManualPower = 0.0;
       private final TrcDataLog.DoubleEntry powerEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/power", null);
       private final TrcDataLog.DoubleEntry posEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pos", "in");
       private final TrcDataLog.DoubleEntry targetEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/target", "in");

       public Elevator()
       {
           super(SUBSYSTEM_NAME, NEED_ZERO_CAL, ButtonAction.class, AnalogAction.class);

           FrcMotorActuator.Params motorParams = new FrcMotorActuator.Params()
               .setPrimaryMotor(
                   Params.MOTOR_NAME, Params.MOTOR_TYPE, Params.MOTOR_INVERTED, true, true,
                   RobotParams.HwConfig.CANID_ELEVATOR_MOTOR, null, null)
               .setPositionScaleAndOffset(Params.INCHES_PER_ROTATION, Params.MIN_POS)
               .setPositionPresets(Params.PRESET_TOLERANCE, Params.POS_PRESETS);
           if (Params.HAS_LOWER_LIMIT_SWITCH)
           {
               motorParams.setLowerLimitSwitch(
                   Params.LOWER_LIMIT_SWITCH_NAME, RobotParams.HwConfig.DIO_ELEVATOR_LOWER_LIMIT,
                   Params.LOWER_LIMIT_SWITCH_INVERTED);
           }
           motor = new FrcMotorActuator(motorParams).getMotor();
           motor.setPositionPidParameters(getPidParams(), null);
           // Cuts the power of a stalled motor. Zero calibration needs it if there is no limit switch.
           motor.setStallProtection(Params.STALL_MIN_POWER, Params.STALL_TOLERANCE, Params.STALL_TIMEOUT, 0.0);
           // Lets the robot measure the gains of the elevator (tune item Elevator.motor.Characterize).
           addCharacterization(
               Params.MOTOR_NAME, motor,
               CmdMechanismCharacterization.Params.forElevator(Params.MIN_POS, Params.MAX_POS)
                   .setMaxPower(Params.POWER_LIMIT));
       }   //Elevator

       private static TrcMotor.PidParams getPidParams()
       {
           return new TrcMotor.PidParams()
               .setPidCoefficients(Params.KP, Params.KI, Params.KD)
               .setPidControlParams(Params.TOLERANCE, false);
       }   //getPidParams

       // For auto tasks. It returns right away and signals the event when the elevator is there.
       public void setPosition(String owner, double position, TrcEvent event, double timeout)
       {
           motor.setPosition(owner, 0.0, position, true, Params.POWER_LIMIT, event, timeout);
       }   //setPosition

       @Override
       public void cancel()
       {
           motor.cancel();
       }   //cancel

       @Override
       public void zeroCalibrate(String owner, TrcEvent completionEvent)
       {
           motor.zeroCalibrate(owner, Params.ZERO_CAL_POWER, completionEvent, Params.ZERO_CAL_TIMEOUT);
       }   //zeroCalibrate

       // Called for turtle mode: go to a safe position.
       @Override
       public void resetState()
       {
           motor.setPosition(Params.MIN_POS, true, Params.POWER_LIMIT);
       }   //resetState

       @Override
       public void subsystemAction(ButtonAction action, boolean pressed)
       {
           switch (action)
           {
               case PresetUp:
                   motor.presetPositionUp(null, Params.POWER_LIMIT);
                   break;

               case PresetDown:
                   motor.presetPositionDown(null, Params.POWER_LIMIT);
                   break;
           }
       }   //subsystemAction

       @Override
       public void subsystemControl(AnalogAction action, double... inputs)
       {
           // Only when the stick has moved, so a stick at rest doesn't stop a preset or an auto task.
           switch (action)
           {
               case Move:
                   double movePower = inputs[0]*Params.POWER_LIMIT;
                   if (movePower != prevMovePower)
                   {
                       // The elevator slows down at its limits and holds its position when the stick is released.
                       // This uses PID control, so the elevator must be tuned first.
                       motor.setPidPower(movePower, Params.POWER_LIMIT, Params.MIN_POS, Params.MAX_POS, true);
                       prevMovePower = movePower;
                   }
                   break;

               case ManualMove:
                   double manualPower = inputs[0]*Params.POWER_LIMIT;
                   if (manualPower != prevManualPower)
                   {
                       motor.setPower(manualPower);
                       prevManualPower = manualPower;
                   }
                   break;
           }
       }   //subsystemControl

       @Override
       public void publishToDashboard()
       {
           // The status is displayed in updateStatus.
       }   //publishToDashboard

       @Override
       public int updateStatus(int lineNum, boolean slowLoop)
       {
           if (slowLoop)
           {
               dashboard.displayPrintf(
                   lineNum, "%s: power=%.3f, pos=%.3f/%.3f", SUBSYSTEM_NAME, motor.getPower(), motor.getPosition(),
                   motor.getPidTarget());
           }

           return lineNum + 1;
       }   //updateStatus

       @Override
       public void updateDataLog(boolean slowLoop)
       {
           powerEntry.append(motor.getPower());
           posEntry.append(motor.getPosition());
           targetEntry.append(motor.getPidTarget());
       }   //updateDataLog

       //
       // Tuning (see Tuning a Subsystem).
       //

       @Override
       public void tuneSubsystem(TuneAction action, String tuneItemName)
       {
           if (tuneItemName.equalsIgnoreCase(Params.MOTOR_NAME))
           {
               tunePositionMotor(action, motor, Params.MIN_POS, Params.MAX_POS, Params.POWER_LIMIT);
           }
       }   //tuneSubsystem

       @Override
       public void updateParamsToDashboard(String tuneItemName)
       {
           if (tuneItemName.equalsIgnoreCase(Params.MOTOR_NAME))
           {
               putTuneParams(getPidParams(), motor.getPosition(), motor::getPosition, motor::getPidTarget);
           }
       }   //updateParamsToDashboard

       @Override
       public void updateParamsFromDashboard(String tuneItemName)
       {
           if (tuneItemName.equalsIgnoreCase(Params.MOTOR_NAME))
           {
               motor.setPositionPidParameters(getTuneParams(), null);
           }
       }   //updateParamsFromDashboard

   }   //class Elevator
   ```
2. In RobotParams.java, add a switch to `Preferences` that turns the subsystem on or off. This is very useful for an unfinished robot, where some subsystems don't exist yet.
   ```java
   public static final boolean useElevator                 = true;
   ```
   In `HwConfig`, add the CAN ID of the motor and the digital input of the lower limit switch if you have one.
   ```java
   public static final int CANID_ELEVATOR_MOTOR            = 17;
   public static final int DIO_ELEVATOR_LOWER_LIMIT        = 0;
   ```
3. In Robot.java, add a public variable under "Other subsystems".
   ```java
   public Elevator elevator;
   ```
   In the constructor, create the subsystem under "Create subsystems".
   ```java
   if (RobotParams.Preferences.useElevator)
   {
       elevator = new Elevator();
   }
   ```
4. In gamepadprofiles/DefaultProfile.java, connect buttons and sticks to the actions of the subsystem. For the elevator, add this to the chain in `createOperatorProfile`. The left stick does `Move`, and `ManualMove` while the AltFunc button (left bumper) is held. No code is needed in FrcTeleOp.java.
   ```java
   .registerAnalogControl(
       Elevator.AnalogAction.Move, Elevator.AnalogAction.ManualMove, AnalogType.LeftStickY)
   .registerButtonAction(ButtonType.DpadUp, Elevator.ButtonAction.PresetUp)
   .registerButtonAction(ButtonType.DpadDown, Elevator.ButtonAction.PresetDown)
   ```
   In gamepadprofiles/TestModeProfile.java, take the stick away while a test moves the robot by itself. Add this to both chains in `createOperatorProfiles`.
   ```java
   .registerAnalogControl(Elevator.AnalogAction.Move, Elevator.AnalogAction.ManualMove)
   ```
VS Code can add the missing imports: click the light bulb next to the error.

### Running the Elevator for the First Time
**Don't just push the stick or a preset button!** They use PID control, which only works if the position of the elevator is correct and the PID coefficients are tuned. Do the following in this order. Before you start, set `POWER_LIMIT` to a low value (e.g. 0.2) and raise it when everything works. Keep a finger on the key that disables the robot, and keep your hands away from the elevator.
1. **Check the direction.** Move the elevator to somewhere in the middle by hand, then enable TeleOp. On the operator gamepad, hold the left bumper and push the left stick up a little. This is `ManualMove`: it moves the motor with the power of the stick, up to `POWER_LIMIT`, but without PID control. The elevator should move up, and `pos` on the dashboard should increase. If the elevator moves down, change `MOTOR_INVERTED`.
   **Without PID control, the elevator does not stop by itself at its ends**, unless it has a limit switch there. Move it slowly and release the stick before it gets to an end.
2. **Calibrate the scale.** Let the elevator down to its lower end and write down `pos`. Move it up with `ManualMove` as far as is safe, and measure with a tape how far it has really moved. If the distance on the dashboard is different, multiply `INCHES_PER_ROTATION` with `actualDistance / reportedDistance`.
3. **Set the position range.** Measure the heights of both ends and update `MIN_POS`, `MAX_POS` and `POS_PRESETS`. Leave some margin at the upper end.
4. **Check zero calibration.** On the operator gamepad, press Back. The elevator moves down slowly and stops at its lower end, and `pos` shows `MIN_POS`. A motor doesn't remember its position when the robot is turned off, so this has to be done every time the robot is turned on.
5. **Add a soft limit.** Now that the position is correct, the motor can protect the upper end, even with `ManualMove`. Add this line at the end of the constructor. It only works after zero calibration.
   ```java
   motor.setSoftPositionLimits(null, Params.MAX_POS, false);
   ```
6. **Tune the PID coefficients** as described in the next section. After that, the stick works without the left bumper, and D-pad up and down move the elevator to its preset positions.

### Tuning a Subsystem
When you tell an elevator to go to 20 inches, PID control moves it there: it compares the position of the elevator with the target many times per second and calculates the motor power from the difference (the error). How well this works depends on a few numbers, the PID coefficients. Finding good values for them is called tuning. Every mechanism needs its own values because each has a different weight, gear ratio and friction.

| Coefficient | What it does | If it is too low | If it is too high |
| --- | --- | --- | --- |
| kP | Power proportional to the error. This is the most important one | Slow, stops before the target | Overshoots, shakes back and forth |
| kI | Adds power the longer an error remains. Most mechanisms don't need it, leave it at 0 | Stops a little before the target | Overshoots, slowly swings back and forth |
| kD | Slows down the mechanism when it gets close to the target | Overshoots | Jerky, noisy |

Subsystems that control velocity, such as a shooter, also use feedforward coefficients: kS (power to overcome friction) and kV (power per unit of velocity).

You don't have to change the code and deploy it for every try. The Test op mode lets you change the coefficients on the dashboard while the robot is running. For the elevator:
1. On the dashboard, select the test "Tune Subsystem" and type in the name of the motor, `Elevator.motor`, as the subsystem name. On the Driver Station, select the Utility op mode "Test" and enable the robot.
2. On the operator gamepad, hold the left bumper and press Start. The dashboard shows the coefficients that are in the code. If the elevator has not been zero calibrated since the robot was turned on, do that first in TeleOp.
3. Type in a target (e.g. 20 inches) on the dashboard and press Start. The elevator moves to the target, and the dashboard shows a graph of its position and the target. D-pad up and down move it to the next preset position. **Back stops it.**
4. Start with a small kP and with kI and kD at 0. Double kP until the elevator gets to the target quickly but starts to overshoot, then go back a little. If it still overshoots, add a little kD. Press Start after each change and try different targets, up and down.
5. Copy the coefficients to `KP`, `KI` and `KD` in the code. The ones on the dashboard are lost when the robot code restarts.

**The robot can also find good coefficients by itself.** This is called characterization: it moves the mechanism in a certain way, measures how it reacts and calculates the coefficients. Type in `Elevator.motor.Characterize` as the subsystem name, then hold the left bumper and press Start to load it. **When you press Start again, the elevator moves by itself through its whole range between `MIN_POS` and `MAX_POS`**, so the scale and the position range must be correct. Any button of the gamepads stops it. When it is done, the dashboard shows the coefficients for `Elevator.motor`. Try them with steps 3 to 5.

### Using the Simulator
The simulator runs your robot code on your computer, so you can try it without a robot.
1. In VS Code, press Ctrl+Shift+P and select "WPILib: Simulate Robot Code". If it asks for extensions, select "Sim GUI" and click OK.
2. In the window "Robot State", select Teleoperated and then the op mode "TeleOp" in the list below it.
3. Drag your gamepad from "System Joysticks" to Joystick[0]. If you don't have a gamepad, drag "Keyboard 0": W and S drive forward and back, A and D sideways, E and R turn.
4. Click Enable and drive.

To see the robot on the field, start AdvantageScope and click File->Connect to Simulator. Open a 2D field and drag `TrcSimulation/RobotPose` to its poses. In the preferences, set the coordinate system to Center/Red.

The simulator doesn't know everything about your robot. For example, it can't tell you if a motor turns the wrong way. So always test on the real robot too.

## TRC Framework Library Features
Our Framework Library provides numerous features. We will list some of them here:
- Cooperative multi-tasking: The robot can operate multiple subsystems at the same time instead of doing things sequentially. This is especially important in autonomous, where every second counts. The rule is simple: do not block the main robot thread (i.e. no busy wait loops and no sleep statements). Just start an operation and get out. The operation signals an event when it is done.
- State machine: The state machine infrastructure (TrcStateMachine) is the core of multi-tasking. Each task uses a state machine to keep track of what it is doing and what it is waiting for.
- Task synchronization: Some tasks have dependencies on each other. For example, autonomous may want to finish driving to a location before shooting. An operation signals an event (TrcEvent) when it is completed, so that the state machine waiting for it can resume. An event can also call a method (callback) instead.
- Timers: TrcTimer manages multiple simultaneous timers. When a timer expires, it signals an event or does a callback. For example, if you want to spin a motor for 3 seconds, start the motor and set a timer whose callback turns it off. This is sometimes called "fire and forget".
- Advanced multi-tasking: The library also supports true multi-threaded tasks (TrcTaskMgr). The main robot thread runs your robot modes and auto tasks. The IO thread reads the sensors and odometry, and does PID control and path following. A task that takes a long time to run, such as vision, can have its own thread. If you write multi-threaded code, you must protect the data the threads share. If you are not familiar with that, stick with cooperative multi-tasking.
- Commands and auto tasks: A TrcCommand is an autonomous strategy. A TrcAutoTask is an operation that involves several subsystems and also works in TeleOp, such as finding a target, aiming and shooting at the press of a button.
- Exclusive subsystem: Auto-assist operations and human drivers may fight each other for the control of a subsystem. For example, while an auto task is aiming the turret, the joystick at its neutral position keeps telling the turret to stop. With exclusive subsystem support, the auto task acquires the ownership of the turret first. Nobody else can operate it until the auto task releases the ownership.
- Inputs:
  - Gamepad: A gamepad profile (TrcGamepad) connects buttons and sticks to the actions of the subsystems. Each driver can have their own profile, selected on the dashboard. This simplifies the TeleOp code tremendously.
  - Sensors: The library supports many types of sensors such as encoders, gyros, distance sensors, color sensors, digital and analog inputs. A trigger (TrcTrigger) monitors a sensor and calls you when its state changes.
  - Dashboard: Choice menus (FrcChoiceMenu) and values on the dashboard let the user provide information before the match, such as the starting position or the autonomous strategy. The alliance comes from the FMS in a match, and from the dashboard when you practice.
- Data filters and processors: In the real world, sensors have noise. The library provides a number of data filters (e.g. IIR, Kalman and spurious filters) to clean up sensor readings. It also provides data converters. For example, a converter turns the readings of a gyro that jumps from 179 to -180 degrees into a continuous value.
- Outputs:
  - Motors: TrcMotor provides the same features for every type of motor controller. It supports PID control for position and velocity on the motor controller or in software, motion profiles, limit switches, position presets, zero calibration, followers, voltage compensation and stall protection. When a stick controls an arm or elevator, it slows down by itself near the position limits.
  - Servos: TrcServo supports positions in physical units, multiple servos moving together and controlling the speed of a servo.
  - Lights and rumble: LED strips and the rumble of a gamepad can show patterns with priorities, e.g. to tell the driver that the robot is ready to shoot.
- Drive bases: The library supports swerve, mecanum and differential drive bases. Swerve and mecanum drive bases support field oriented driving. The position on the field is tracked by odometry, and vision can correct it with AprilTags.
- Path following: Pure Pursuit Drive (TrcPurePursuitDrive) follows a path of waypoints. The path can be planned in advance or created during the match, e.g. to drive to an object found by vision. PID Drive (TrcPidDrive) drives to a single point.
- Vision: The library works with PhotonVision for detecting AprilTags and game elements. It runs on its own thread, so it doesn't slow down the robot.
- Tuning and characterization: The robot can measure the parameters of its drive base and its mechanisms by itself.
- Logging: The trace log tells what the code has decided and why. The data log records numbers such as positions and velocities for graphs in AdvantageScope, and it can replay the movement of the robot on the field. Both are super important for finding out after a match what went wrong.
- Simulation: Motors, mechanisms and the drive base are simulated, so you can test most of your code before the robot is built.

## Getting Help
### Documentation
All classes of our Framework Library have Javadoc in the source code. In VS Code, hover over the name of a class or a method to read it, or press F12 to jump to its source code. [ARCHITECTURE.md](ARCHITECTURE.md) explains how the pieces work together. The documentation of WPILib is [here](https://docs.wpilib.org).

### Sample Code
The SampleCode branch of this repository has samples of commonly used subsystems.

### Questions
If you have questions about the library or found a bug, please open an issue [here](https://github.com/trc492/FrcTemplate/issues).
