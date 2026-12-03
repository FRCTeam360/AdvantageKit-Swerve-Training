package frc.robot.subsystems.indexer;

public class IndexerIOSparkMax implements IndexerIO {
  //   private final SparkMax indexerMotor;

  //   private final RelativeEncoder encoder;
  //   private final SparkMaxConfig sparkMaxConfig = new SparkMaxConfig();
  //   private final SparkClosedLoopController closedLoopController;

  @Override
  public void setDutyCycle(double dutyCycle) {
    // Implementation for setting duty cycle on TalonFX
  }

  @Override
  public void setVelocity(double velocity) {
    // Implementation for setting velocity on TalonFX
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    // Implementation for updating inputs from TalonFX
  }
}
