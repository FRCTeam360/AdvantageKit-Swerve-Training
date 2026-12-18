package frc.lib.mechanism;

import com.ctre.phoenix6.StatusSignal;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class MotorIOSparkMax implements MotorIO {
    SparkMax spark;
    SparkMaxConfig config;

    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> statorCurrent;
    private final StatusSignal<Current> supplyCurrent;
    private final StatusSignal<Temperature> temp;

    public MotorIOSparkMax() {
        spark = new SparkMax(0, null);
        config = new SparkMaxConfig();

        // position = spark.
        // velocity = spark.();
        // appliedVolts = spark.getMotorVoltage();
        // statorCurrent = spark.getStatorCurrent();
        // supplyCurrent = spark.getSupplyCurrent();
        // temp = spark.getDeviceTemp();
    }

    @Override
    public void setVelocity(double velocity) {
        spark.set(velocity);
    }

    @Override
    public void stop() {
        spark.stopMotor();
    }
}
