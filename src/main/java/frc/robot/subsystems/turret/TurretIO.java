package frc.robot.subsystems.turret;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface TurretIO {
    @AutoLog
    class TurretIOInputs {
        /** Mechanism angle, 0 = robot-forward, CCW positive. Not wrapped (stays within travel). */
        public double positionRad = 0.0;
        public double velocityRadPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double currentAmps = 0.0;
    }

    enum TurretIOOutputMode {
        POSITION,
        VOLTAGE,
        STOP
    }

    class TurretIOOutputs {
        @AutoLogOutput(key = "Turret/Output Mode")
        public TurretIOOutputMode mode = TurretIOOutputMode.STOP;

        /** Mechanism angle setpoint, already wrapped into the travel limits. */
        @AutoLogOutput(key = "Turret/Setpoint Rad")
        public double positionRad = 0.0;

        @AutoLogOutput(key = "Turret/Feedforward Volts")
        public double feedforwardVolts = 0.0;

        @AutoLogOutput(key = "Turret/Applied Volts")
        public double voltageOutput = 0.0;
    }

    default void updateInputs(TurretIOInputs inputs) {}

    default void applyOutputs(TurretIOOutputs outputs) {}
}
