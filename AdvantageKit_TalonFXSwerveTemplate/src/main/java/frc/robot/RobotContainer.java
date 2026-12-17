// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.DriveCommands;
import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;
import frc.robot.subsystems.Launcher.Flywheel;
import frc.robot.subsystems.Launcher.FlywheelIOSim;
import frc.robot.subsystems.Launcher.FlywheelIOTalonFX;
import frc.robot.subsystems.Roller;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOMapleSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private final Vision vision;

  private final Flywheel flywheel;

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  // Simulation
  private static final Pose2d SIM_START_POSE = new Pose2d(3.0, 3.0, Rotation2d.kZero);
  private SwerveDriveSimulation driveSimulation = null;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Robot type: the only place that decides which robot's configuration is used. Everything
    // below receives its configuration through its constructor.
    final DriveConfig driveConfig;
    switch (Constants.robotType) {
      case COMPBOT_2025:
        driveConfig = DriveConfig.compbot2025();
        break;

      case COMPBOT_2024:
      case COMPBOT_2026:
      default:
        // TODO: These robots have no Tuner X file of their own yet
        DriverStation.reportWarning(
            "No drive config for " + Constants.robotType + ", using the template example values",
            false);
        driveConfig = DriveConfig.templateExample();
        break;
    }

    // Mode: decides which IO implementations are created
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and
        // a CANcoder
        drive =
            new Drive(
                driveConfig,
                new GyroIOPigeon2(driveConfig.drivetrainConstants(), driveConfig.canBus()),
                new ModuleIOTalonFX(driveConfig.frontLeft(), driveConfig.canBus()),
                new ModuleIOTalonFX(driveConfig.frontRight(), driveConfig.canBus()),
                new ModuleIOTalonFX(driveConfig.backLeft(), driveConfig.canBus()),
                new ModuleIOTalonFX(driveConfig.backRight(), driveConfig.canBus()),
                (robotPose) -> {});

        // The ModuleIOTalonFXS implementation provides an example implementation for
        // TalonFXS controller connected to a CANdi with a PWM encoder. The
        // implementations
        // of ModuleIOTalonFX, ModuleIOTalonFXS, and ModuleIOSpark (from the Spark
        // swerve
        // template) can be freely intermixed to support alternative hardware
        // arrangements.
        // Please see the AdvantageKit template documentation for more information:
        // https://docs.advantagekit.org/getting-started/template-projects/talonfx-swerve-template#custom-module-implementations
        //
        // drive =
        // new Drive(
        // new GyroIOPigeon2(driveConfig.drivetrainConstants(), driveConfig.canBus()),
        // new ModuleIOTalonFXS(TunerConstants.FrontLeft, driveConfig.canBus()),
        // new ModuleIOTalonFXS(TunerConstants.FrontRight, driveConfig.canBus()),
        // new ModuleIOTalonFXS(TunerConstants.BackLeft, driveConfig.canBus()),
        // new ModuleIOTalonFXS(TunerConstants.BackRight, driveConfig.canBus()));

        vision =
            new Vision(
                drive::addVisionMeasurement,
                new VisionIOLimelight(VisionConstants.camera0Name, drive::getRotation));

        flywheel = new Flywheel(new FlywheelIOTalonFX());
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        // maple-sim simulates the chassis, so the modules and gyro read from that simulation
        driveSimulation =
            new SwerveDriveSimulation(Drive.getMapleSimConfig(driveConfig), SIM_START_POSE);
        SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);
        drive =
            new Drive(
                driveConfig,
                new GyroIOSim(driveSimulation.getGyroSimulation()),
                new ModuleIOMapleSim(driveConfig.frontLeft(), driveSimulation.getModules()[0]),
                new ModuleIOMapleSim(driveConfig.frontRight(), driveSimulation.getModules()[1]),
                new ModuleIOMapleSim(driveConfig.backLeft(), driveSimulation.getModules()[2]),
                new ModuleIOMapleSim(driveConfig.backRight(), driveSimulation.getModules()[3]),
                driveSimulation::setSimulationWorldPose);

        vision =
            new Vision(
                drive::addVisionMeasurement,
                new VisionIOPhotonVisionSim(
                    VisionConstants.camera0Name, VisionConstants.robotToCamera0, drive::getPose));
        flywheel = new Flywheel(new FlywheelIOSim());
        break;

      default:
        // Replayed robot, disable IO implementations

        drive =
            new Drive(
                driveConfig,
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                (robotPose) -> {});

        vision = new Vision(drive::addVisionMeasurement, new VisionIO() {});
        flywheel = new Flywheel(new FlywheelIOTalonFX());
        break;
    }

    configureBLineLogging();

    // Populate all options before publishing the chooser so dashboards receive the full option
    // list.
    SendableChooser<Command> chooser = AutoBuilder.buildAutoChooser();
    addBLineAuto(chooser, "example_a");
    addBLineAuto(chooser, "example_b");
    addBLineAuto(chooser, "test_path1");

    // Set up SysId routines
    chooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    chooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    chooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    chooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    chooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    chooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

    autoChooser = new LoggedDashboardChooser<>("Auto Choices", chooser);

    // Configure the button bindings
    configureButtonBindings();
  }

  private void configureBLineLogging() {
    FollowPath.setDoubleLoggingConsumer(
        value -> Logger.recordOutput(value.getFirst(), value.getSecond()));
    FollowPath.setBooleanLoggingConsumer(
        value -> Logger.recordOutput(value.getFirst(), value.getSecond()));
    FollowPath.setPoseLoggingConsumer(
        value -> Logger.recordOutput(value.getFirst(), value.getSecond()));
    FollowPath.setTranslationListLoggingConsumer(
        value -> Logger.recordOutput(value.getFirst(), value.getSecond()));
  }

  private void addBLineAuto(SendableChooser<Command> chooser, String pathName) {
    try {
      Path path = new Path(pathName);
      if (!path.isValid()) {
        DriverStation.reportError("BLine path '" + pathName + "' is invalid", false);
        return;
      }

      FollowPath.Builder pathBuilder =
          new FollowPath.Builder(
                  drive,
                  drive::getPose,
                  drive::getRobotRelativeSpeeds,
                  drive::runVelocity,
                  new PIDController(2.0, 0.0, 0.0),
                  new PIDController(1.0, 0.0, 0.0),
                  new PIDController(0.2, 0.0, 0.0))
              // BLine paths are authored in blue-origin coordinates; let BLine handle red-alliance
              // flipping rather than applying the custom transforms in BLinePaths as well.
              .withDefaultShouldFlip()
              .withTRatioBasedTranslationHandoffs(true);

      Command auto = pathBuilder.withPoseReset(drive::setPose).build(path);
      chooser.addOption("BLine / " + pathName, auto);
    } catch (RuntimeException exception) {
      DriverStation.reportError(
          "Failed to load BLine path '" + pathName + "': " + exception.getMessage(), false);
    }
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    Roller roller = new Roller();
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    // Lock to 0° when A button is held
    controller
        .a()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> Rotation2d.kZero));

    // Switch to X pattern when X button is pressed
    controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

    // Reset gyro to 0° when B button is pressed
    controller
        .b()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)),
                    drive)
                .ignoringDisable(true));
    // does the roller roll and the roll of the and roller the rolling
    controller.y().onTrue(new InstantCommand(() -> roller.setDutyCycle(1.0)));
    controller.y().onFalse(new InstantCommand(() -> roller.stop()));

    controller.leftBumper().whileTrue(flywheel.setDutyCycleCommand(() -> 1.0));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
  /** Moves the simulated robot back to its starting pose and resets the field. Sim only. */
  public void resetSimulation() {
    if (Constants.currentMode != Constants.Mode.SIM) return;

    drive.setPose(SIM_START_POSE);
    SimulatedArena.getInstance().resetFieldForAuto();
  }

  /** Steps the physics simulation and logs the true robot pose and game pieces. Sim only. */
  public void updateSimulation() {
    if (Constants.currentMode != Constants.Mode.SIM) return;

    SimulatedArena.getInstance().simulationPeriodic();
    Logger.recordOutput(
        "FieldSimulation/RobotPosition", driveSimulation.getSimulatedDriveTrainPose());
    Logger.recordOutput(
        "FieldSimulation/Fuel", SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel"));
  }
}
