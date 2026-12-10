package frc.robot.commands;

import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Launcher.Flywheel;
import frc.robot.subsystems.Roller;

/**
 * Registers PathPlanner named commands for the mechanisms on this robot.
 *
 * <p>Every command here is fire-and-forget: it sets the mechanism output once and finishes
 * immediately, so it never stalls a sequential autonomous routine. Use a parallel path or a wait
 * after the command to keep a mechanism running, and the matching "stop" command to turn it off.
 */
public final class AutoCommandsPathPlanner {
  /** Roller output while running (duty cycle, -1.0 to 1.0). */
  private static final double ROLLER_DUTY_CYCLE = 1.0;

  /** Flywheel output while spun up (duty cycle, -1.0 to 1.0). */
  private static final double FLYWHEEL_DUTY_CYCLE = 1.0;

  private AutoCommandsPathPlanner() {}

  /**
   * Registers every named command used by the PathPlanner autonomous routines.
   *
   * <p>Call this after {@code AutoBuilder} is configured (the {@link
   * frc.robot.subsystems.drive.Drive} constructor does this) and before the autos are built.
   *
   * @param flywheel the launcher flywheel subsystem
   * @param roller the roller subsystem
   */
  public static void registerCommands(Flywheel flywheel, Roller roller) {
    NamedCommands.registerCommand("run roller", setRollerCommand(roller, ROLLER_DUTY_CYCLE));
    NamedCommands.registerCommand("stop roller", stopRollerCommand(roller));
    NamedCommands.registerCommand(
        "spin up flywheel", setFlywheelCommand(flywheel, FLYWHEEL_DUTY_CYCLE));
    NamedCommands.registerCommand("stop flywheel", setFlywheelCommand(flywheel, 0.0));
    NamedCommands.registerCommand("shoot", shootCommand(flywheel, roller));
    NamedCommands.registerCommand("stop all", stopAllCommand(flywheel, roller));
  }

  private static Command setRollerCommand(Roller roller, double dutyCycle) {
    return Commands.runOnce(() -> roller.setDutyCycle(dutyCycle), roller);
  }

  private static Command stopRollerCommand(Roller roller) {
    return Commands.runOnce(roller::stop, roller);
  }

  private static Command setFlywheelCommand(Flywheel flywheel, double dutyCycle) {
    return Commands.runOnce(() -> flywheel.setDutyCycle(dutyCycle), flywheel);
  }

  /** Starts the flywheel and the roller together so the launcher can feed a game piece. */
  private static Command shootCommand(Flywheel flywheel, Roller roller) {
    return Commands.runOnce(
        () -> {
          flywheel.setDutyCycle(FLYWHEEL_DUTY_CYCLE);
          roller.setDutyCycle(ROLLER_DUTY_CYCLE);
        },
        flywheel,
        roller);
  }

  /** Stops every mechanism this class can control, useful at the end of an auto. */
  private static Command stopAllCommand(Flywheel flywheel, Roller roller) {
    return Commands.runOnce(
        () -> {
          flywheel.setDutyCycle(0.0);
          roller.stop();
        },
        flywheel,
        roller);
  }
}
