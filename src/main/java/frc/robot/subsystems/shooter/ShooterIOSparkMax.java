package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

public class ShooterIOSparkMax implements ShooterIO {
    private final SparkMax motor = new SparkMax(SHOOTER_MOTOR_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder = motor.getEncoder();
    private final SparkClosedLoopController controller = motor.getClosedLoopController();

    public ShooterIOSparkMax() {
        var config = new SparkMaxConfig();
        config.inverted(INVERTED)
                .idleMode(IdleMode.kCoast) // let the flywheel spin down on its own
                .voltageCompensation(12)
                .smartCurrentLimit(CURRENT_LIMIT_AMPS);
        config.encoder
                .positionConversionFactor(2.0 * Math.PI / GEAR_RATIO) // motor rotations -> flywheel rad
                .velocityConversionFactor(2.0 * Math.PI / 60.0 / GEAR_RATIO) // motor RPM -> flywheel rad/s
                .uvwMeasurementPeriod(10)
                .uvwAverageDepth(2);
        config.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder).pid(KP, 0.0, KD);
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
        inputs.velocityRadPerSec = encoder.getVelocity();
        inputs.appliedVolts = motor.getBusVoltage() * motor.getAppliedOutput();
        inputs.currentAmps = motor.getOutputCurrent();
        inputs.temperatureCelsius = motor.getMotorTemperature();
    }

    @Override
    public void applyOutputs(ShooterIOOutputs outputs) {
        switch (outputs.mode) {
            case STOP -> motor.stopMotor();
            case VOLTAGE -> motor.setVoltage(outputs.voltageOutput);
            case VELOCITY -> controller.setSetpoint(
                    outputs.velocityRadPerSec,
                    ControlType.kVelocity,
                    ClosedLoopSlot.kSlot0,
                    outputs.feedforwardVolts,
                    ArbFFUnits.kVoltage);
        }
    }
}
