package frc.robot.subsystems.indexer;

import org.littletonrobotics.junction.AutoLog;

public interface IndexerIO {
  @AutoLog
  public static class FlywheelIOInputs {
    double[] statorCurrentAmps = new double[2];
    double[] velocityRPM = new double[2];
    double[] voltages = new double[2];
  }

  public void setDutyCycle(double dutyCycle);

  public void setVelocity(double velocity);

  public default void updateInputs(FlywheelIOInputs inputs) {}
}
