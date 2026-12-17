package frc.robot.subsystems.HopperRoller;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;

public class HopperRollerIOSparkFlex implements HopperRollerIO {
  private final SparkFlex hopperRollerMotor;

  private final RelativeEncoder encoder;
  private final SparkFlexConfig sparkFlexConfig = new SparkFlexConfig();
  private final SparkClosedLoopController closedLoopController;

  public HopperRollerIOSparkFlex() {
    hopperRollerMotor = new SparkFlex(40, MotorType.kBrushless);
    encoder = hopperRollerMotor.getEncoder();

    closedLoopController = hopperRollerMotor.getClosedLoopController();
  }

  public void updateInputs(HopperRollerIOInputs inputs) {
    inputs.position = encoder.getPosition();
    inputs.statorCurrent = hopperRollerMotor.getOutputCurrent();
    inputs.supplyCurrent =
        hopperRollerMotor.getOutputCurrent() * hopperRollerMotor.getAppliedOutput();
    inputs.velocity = encoder.getVelocity();
    inputs.voltage = hopperRollerMotor.getBusVoltage() * hopperRollerMotor.getAppliedOutput();
  }

  public void setDutyCycle(double dutyCycle) {
    hopperRollerMotor.set(dutyCycle);
  }

  public void setVelocity(double rpm) {
    closedLoopController.setSetpoint(rpm, ControlType.kVelocity);
  }
}
