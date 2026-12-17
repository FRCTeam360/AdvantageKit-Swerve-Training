package frc.robot.subsystems.HopperRoller;

import org.littletonrobotics.junction.AutoLog;

public interface HopperRollerIO {

  @AutoLog
  public static class HopperRollerIOInputs {
    public double voltage = 0.0;
    public double supplyCurrent = 0.0;
    public double statorCurrent = 0.0;
    public double velocity = 0.0;
    public double position = 0.0;
  }

  public default void updateInputs(HopperRollerIOInputs inputs) {}

  public void setDutyCycle(double dutyCycle);

  public void setVelocity(double rpm);
}
