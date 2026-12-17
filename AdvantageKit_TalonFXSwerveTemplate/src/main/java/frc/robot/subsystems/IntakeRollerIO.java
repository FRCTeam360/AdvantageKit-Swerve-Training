package frc.robot.subsystems;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeRollerIO extends StateMachineSubsystemIO<IntakeRollerIOInputsAutoLogged> {
  /** Creates a new IntakeRollerIO. */
  @AutoLog
  public static class IntakeRollerIOInputs {
    public double position = 0.0;
    public double velocity = 0.0;
    public double dutyCycle = 0.0;
    public double current = 0.0;
  }

  public void setDutyCycle(double dutyCycle);

  public void stop();
}
