package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.IntakeRoller.IntakeRollerStates;
import org.littletonrobotics.junction.Logger;

public class SuperStructure extends SubsystemBase {
  // Enums
  public enum SuperWantedStates {
    IDLE,
    INTAKING,
    EJECTING
  }

  public enum SuperInternalStates {
    IDLE,
    INTAKING,
    EJECTING
  }

  // Fields
  private final IntakeRoller intakeRoller;

  // State variables
  private SuperWantedStates wantedSuperState = SuperWantedStates.IDLE;
  private SuperInternalStates currentSuperState = SuperInternalStates.IDLE;
  private SuperInternalStates previousSuperState = SuperInternalStates.IDLE;

  public SuperStructure(IntakeRoller intakeRoller) {
    this.intakeRoller = intakeRoller;
  }

  private void updateState() {
    previousSuperState = currentSuperState;

    switch (wantedSuperState) {
      case INTAKING:
        intakeRoller.setWantedState(IntakeRollerStates.INTAKING);
        currentSuperState = SuperInternalStates.INTAKING;
        break;
      case EJECTING:
        intakeRoller.setWantedState(IntakeRollerStates.REVERSING);
        currentSuperState = SuperInternalStates.EJECTING;
        break;
      case IDLE:
      default:
        intakeRoller.setWantedState(IntakeRollerStates.OFF);
        currentSuperState = SuperInternalStates.IDLE;
        break;
    }
  }

  public SuperInternalStates getCurrentSuperState() {
    return currentSuperState;
  }

  public void setWantedSuperState(SuperWantedStates superState) {
    this.wantedSuperState = superState;
  }

  public Command setStateCommand(SuperWantedStates superState) {
    return new InstantCommand(() -> setWantedSuperState(superState));
  }

  @Override
  public void periodic() {
    updateState();

    Logger.recordOutput("Superstructure/WantedSuperState", wantedSuperState);
    Logger.recordOutput("Superstructure/CurrentSuperState", currentSuperState);
    Logger.recordOutput("Superstructure/PreviousSuperState", previousSuperState);
  }
}
