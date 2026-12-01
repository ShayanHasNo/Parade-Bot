package frc.robot.subsystems.conveyor;

import static frc.robot.subsystems.conveyor.ConveyorConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.util.Units;

public class ConveyorIOSparkMax implements ConveyorIO {
    private final SparkMax motor = new SparkMax(CONVEYOR_MOTOR_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder = motor.getEncoder();

    public ConveyorIOSparkMax() {
        var config = new SparkMaxConfig();
        config.inverted(INVERTED)
                .idleMode(IdleMode.kBrake)
                .voltageCompensation(12)
                .smartCurrentLimit(CURRENT_LIMIT_AMPS);
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(ConveyorIOInputs inputs) {
        inputs.velocityRadPerSec = Units.rotationsPerMinuteToRadiansPerSecond(encoder.getVelocity());
        inputs.appliedVolts = motor.getBusVoltage() * motor.getAppliedOutput();
        inputs.currentAmps = motor.getOutputCurrent();
    }

    @Override
    public void applyOutputs(ConveyorIOOutputs outputs) {
        switch (outputs.mode) {
            case STOP -> motor.stopMotor();
            case VOLTAGE -> motor.setVoltage(outputs.voltageOutput);
        }
    }
}
