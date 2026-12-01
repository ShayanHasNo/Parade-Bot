package frc.robot.subsystems.turret;

import static frc.robot.subsystems.turret.TurretConstants.*;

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

/**
 * Turret on a Spark Max with the NEO's built-in encoder.
 *
 * <p>The encoder is zeroed when the code starts, so <b>the turret must be facing robot-forward at
 * power on</b>. Swap in an absolute encoder if that isn't practical.
 */
public class TurretIOSparkMax implements TurretIO {
    private final SparkMax motor = new SparkMax(TURRET_MOTOR_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder = motor.getEncoder();
    private final SparkClosedLoopController controller = motor.getClosedLoopController();

    public TurretIOSparkMax() {
        var config = new SparkMaxConfig();
        config.inverted(INVERTED)
                .idleMode(IdleMode.kBrake)
                .voltageCompensation(12)
                .smartCurrentLimit(CURRENT_LIMIT_AMPS);
        config.encoder
                .positionConversionFactor(2.0 * Math.PI / GEAR_RATIO) // motor rotations -> turret rad
                .velocityConversionFactor(2.0 * Math.PI / 60.0 / GEAR_RATIO); // motor RPM -> turret rad/s
        // No position wrapping: the turret has hard travel limits, wrapping is decided in Turret.java
        config.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder).pid(KP, 0.0, KD);
        config.softLimit
                .forwardSoftLimit(MAX_ANGLE_RAD + SOFT_LIMIT_MARGIN_RAD)
                .forwardSoftLimitEnabled(true)
                .reverseSoftLimit(MIN_ANGLE_RAD - SOFT_LIMIT_MARGIN_RAD)
                .reverseSoftLimitEnabled(true);
        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        encoder.setPosition(0.0);
    }

    @Override
    public void updateInputs(TurretIOInputs inputs) {
        inputs.positionRad = encoder.getPosition();
        inputs.velocityRadPerSec = encoder.getVelocity();
        inputs.appliedVolts = motor.getBusVoltage() * motor.getAppliedOutput();
        inputs.currentAmps = motor.getOutputCurrent();
    }

    @Override
    public void applyOutputs(TurretIOOutputs outputs) {
        switch (outputs.mode) {
            case STOP -> motor.stopMotor();
            case VOLTAGE -> motor.setVoltage(outputs.voltageOutput);
            case POSITION -> controller.setSetpoint(
                    outputs.positionRad,
                    ControlType.kPosition,
                    ClosedLoopSlot.kSlot0,
                    outputs.feedforwardVolts,
                    ArbFFUnits.kVoltage);
        }
    }
}
