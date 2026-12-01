package frc.robot.subsystems.turretfeeder;

import static frc.robot.subsystems.turretfeeder.TurretFeederConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.util.Units;

public class TurretFeederIOSparkMax implements TurretFeederIO {
    private final SparkMax top = new SparkMax(TOP_MOTOR_ID, MotorType.kBrushless);
    private final SparkMax bottom = new SparkMax(BOTTOM_MOTOR_ID, MotorType.kBrushless);
    private final RelativeEncoder topEncoder = top.getEncoder();
    private final RelativeEncoder bottomEncoder = bottom.getEncoder();

    public TurretFeederIOSparkMax() {
        configure(top, TOP_INVERTED);
        configure(bottom, BOTTOM_INVERTED);
    }

    private static void configure(SparkMax motor, boolean inverted) {
        var config = new SparkMaxConfig();
        config.inverted(inverted)
                .idleMode(IdleMode.kBrake)
                .voltageCompensation(12)
                .smartCurrentLimit(CURRENT_LIMIT_AMPS);
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(TurretFeederIOInputs inputs) {
        inputs.topVelocityRadPerSec = Units.rotationsPerMinuteToRadiansPerSecond(topEncoder.getVelocity());
        inputs.topAppliedVolts = top.getBusVoltage() * top.getAppliedOutput();
        inputs.topCurrentAmps = top.getOutputCurrent();

        inputs.bottomVelocityRadPerSec =
                Units.rotationsPerMinuteToRadiansPerSecond(bottomEncoder.getVelocity());
        inputs.bottomAppliedVolts = bottom.getBusVoltage() * bottom.getAppliedOutput();
        inputs.bottomCurrentAmps = bottom.getOutputCurrent();
    }

    @Override
    public void applyOutputs(TurretFeederIOOutputs outputs) {
        switch (outputs.mode) {
            case STOP -> {
                top.stopMotor();
                bottom.stopMotor();
            }
            case VOLTAGE -> {
                top.setVoltage(outputs.topVolts);
                bottom.setVoltage(outputs.bottomVolts);
            }
        }
    }
}
