package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

public class IntakeRoller
    extends StateMachineSubsystem<IntakeRollerIOInputsAutoLogged, IntakeRollerIO> {
  // Constants
  private static final double INTAKING_DUTY_CYCLE = 1.0;
  private static final double REVERSING_DUTY_CYCLE = -1.0;

  // Enums
  public enum IntakeRollerStates {
    OFF,
    INTAKING,
    REVERSING
  }

  // State variables
  private IntakeRollerStates wantedState = IntakeRollerStates.OFF;
  private IntakeRollerStates currentState = IntakeRollerStates.OFF;
  private IntakeRollerStates previousState = IntakeRollerStates.OFF;

  public IntakeRoller(IntakeRollerIO io) {
    super(io, new IntakeRollerIOInputsAutoLogged());
  }

  public IntakeRollerStates getState() {
    return currentState;
  }

  public void setWantedState(IntakeRollerStates state) {
    wantedState = state;
  }

  @Override
  protected void updateState() {
    previousState = currentState;

    switch (wantedState) {
      case INTAKING:
        currentState = IntakeRollerStates.INTAKING;
        break;
      case REVERSING:
        currentState = IntakeRollerStates.REVERSING;
        break;
      case OFF:
      default:
        currentState = IntakeRollerStates.OFF;
        break;
    }
  }

  @Override
  protected void applyState() {
    switch (currentState) {
      case INTAKING:
        setDutyCycle(INTAKING_DUTY_CYCLE);
        break;
      case REVERSING:
        setDutyCycle(REVERSING_DUTY_CYCLE);
        break;
      case OFF:
      default:
        stop();
        break;
    }
  }

  // IO delegation methods

  public void setDutyCycle(double dutyCycle) {
    io.setDutyCycle(dutyCycle);
  }

  public void stop() {
    io.stop();
  }

  /** Direct duty-cycle command for driving the roller outside the state machine. */
  public Command setDutyCycleCmd(double dutyCycle) {
    return setDutyCycleCmd(() -> dutyCycle);
  }

  /** Direct duty-cycle command for driving the roller outside the state machine. */
  public Command setDutyCycleCmd(DoubleSupplier dutyCycleSupplier) {
    return this.runEnd(
        () -> io.setDutyCycle(dutyCycleSupplier.getAsDouble()), () -> io.setDutyCycle(0.0));
  }

  @Override
  protected void logOutputs() {
    Logger.recordOutput("Superstructure/Subsystems/IntakeRoller/WantedState", wantedState);
    Logger.recordOutput("Superstructure/Subsystems/IntakeRoller/CurrentState", currentState);
    Logger.recordOutput("Superstructure/Subsystems/IntakeRoller/PreviousState", previousState);
    Logger.recordOutput("Superstructure/Subsystems/IntakeRoller/ControlState", controlState);
  }
}
