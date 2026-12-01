package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface ShooterIO {
    @AutoLog
    class ShooterIOInputs {
        public double velocityRadPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;
        public double temperatureCelsius = 0.0;
    }

    enum ShooterIOOutputMode {
        VELOCITY,
        VOLTAGE,
        STOP
    }

    class ShooterIOOutputs {
        @AutoLogOutput(key = "Shooter/Output Mode")
        public ShooterIOOutputMode mode = ShooterIOOutputMode.STOP;

        @AutoLogOutput(key = "Shooter/Velocity Setpoint")
        public double velocityRadPerSec = 0.0;

        @AutoLogOutput(key = "Shooter/Feedforward Volts")
        public double feedforwardVolts = 0.0;

        @AutoLogOutput(key = "Shooter/Applied Volts")
        public double voltageOutput = 0.0;
    }

    default void updateInputs(ShooterIOInputs inputs) {}

    default void applyOutputs(ShooterIOOutputs outputs) {}
}
