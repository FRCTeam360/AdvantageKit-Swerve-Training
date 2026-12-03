package frc.robot.subsystems.indexer;

import org.littletonrobotics.junction.AutoLog;

public interface IndexerIO {
  @AutoLog
  public static class IndexerIOInputs {
    double statorCurrentAmp;
    double velocityRPM;
    double voltage;
    double position;
    double supplyCurrent;
  }

  public void setDutyCycle(double dutyCycle);

  public void setVelocity(double velocity);

  public default void updateInputs(IndexerIOInputs inputs) {}
}
