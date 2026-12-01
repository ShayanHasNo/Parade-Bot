package frc.robot.subsystems.turretfeeder;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface TurretFeederIO {
    @AutoLog
    class TurretFeederIOInputs {
        public double topVelocityRadPerSec = 0.0;
        public double topAppliedVolts = 0.0;
        public double topCurrentAmps = 0.0;

        public double bottomVelocityRadPerSec = 0.0;
        public double bottomAppliedVolts = 0.0;
        public double bottomCurrentAmps = 0.0;
    }

    enum TurretFeederIOOutputMode {
        VOLTAGE,
        STOP
    }

    class TurretFeederIOOutputs {
        @AutoLogOutput(key = "TurretFeeder/Output Mode")
        public TurretFeederIOOutputMode mode = TurretFeederIOOutputMode.STOP;

        @AutoLogOutput(key = "TurretFeeder/Top Volts")
        public double topVolts = 0.0;

        @AutoLogOutput(key = "TurretFeeder/Bottom Volts")
        public double bottomVolts = 0.0;
    }

    default void updateInputs(TurretFeederIOInputs inputs) {}

    default void applyOutputs(TurretFeederIOOutputs outputs) {}
}
