package frc.robot.subsystems.indexer;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

public class IndexerIOSparkMax implements IndexerIO {

  private final SparkMax indexerMotor;
  private final RelativeEncoder encoder;
  private final SparkMaxConfig sparkMaxConfig = new SparkMaxConfig();
  private final SparkClosedLoopController closedLoopController;

  public IndexerIOSparkMax() {
    indexerMotor = new SparkMax(55, MotorType.kBrushless);
    encoder = indexerMotor.getEncoder();
    sparkMaxConfig.idleMode(IdleMode.kCoast);
    sparkMaxConfig.inverted(false);
    closedLoopController = indexerMotor.getClosedLoopController();
  }

  @Override
  public void setDutyCycle(double dutyCycle) {
    indexerMotor.set(dutyCycle);
  }

  @Override
  public void setVelocity(double velocity) {
    closedLoopController.setSetpoint(1000, ControlType.kVelocity);
  }

  @Override
  public void updateInputs(IndexerIOInputs inputs) {
    // Implementation for updating inputs from TalonFX
    inputs.position = encoder.getPosition();
    inputs.statorCurrentAmp = indexerMotor.getOutputCurrent();
    inputs.supplyCurrent = 0;
    inputs.velocityRPM = encoder.getVelocity();
    inputs.voltage = indexerMotor.getBusVoltage() * indexerMotor.getAppliedOutput();
  }
}
