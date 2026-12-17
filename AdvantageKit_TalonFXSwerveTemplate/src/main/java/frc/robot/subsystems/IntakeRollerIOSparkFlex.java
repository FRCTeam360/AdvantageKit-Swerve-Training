package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import frc.robot.Constants;

public class IntakeRollerIOSparkFlex implements IntakeRollerIO {
  private final SparkFlex motor;
  private final RelativeEncoder encoder;

  public IntakeRollerIOSparkFlex() {
    motor = new SparkFlex(Constants.IntakeRollerConstants.CAN_ID, MotorType.kBrushless);
    encoder = motor.getEncoder();
  }

  @Override
  public void updateInputs(IntakeRollerIOInputsAutoLogged inputs) {
    inputs.position = encoder.getPosition();
    inputs.velocity = encoder.getVelocity();
    inputs.dutyCycle = motor.getAppliedOutput();
    inputs.current = motor.getOutputCurrent();
  }

  @Override
  public void setDutyCycle(double dutyCycle) {
    motor.set(dutyCycle);
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }
}
