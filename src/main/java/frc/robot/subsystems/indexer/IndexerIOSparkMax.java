package frc.robot.subsystems.indexer;

import static frc.robot.subsystems.indexer.IndexerConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DigitalInput;

public class IndexerIOSparkMax implements IndexerIO {

    private final SparkMax motor;

    public IndexerIOSparkMax() {
        motor = new SparkMax(INDEXER_MOTOR_ID, MotorType.kBrushed);

        var config = new SparkMaxConfig();
        config.inverted(true)
                .idleMode(IdleMode.kBrake)
                .voltageCompensation(12)
                .smartCurrentLimit(30);

        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    }

    @Override
    public void updateInputs(IndexerIOInputs inputs) {
        inputs.percentOutput = motor.get();
        inputs.volts = motor.getBusVoltage() * motor.getAppliedOutput();
        inputs.amps = motor.getOutputCurrent();
    }

    @Override
    public void applyOutputs(IndexerIOOutputs outputs){
        switch (outputs.mode) {
            case STOP:
                motor.setVoltage(0.0);
            case VOLTAGE:
                motor.setVoltage(outputs.voltageOutput);
        }
    }
}
