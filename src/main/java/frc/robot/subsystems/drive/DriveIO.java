package frc.robot.subsystems.drive;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface DriveIO {
    @AutoLog
    class DriveIOInputs {
        public double leftAppliedVolts = 0.0;
        public double leftCurrentAmps = 0.0;
        public double leftVelocityRadPerSec = 0.0;

        public double rightAppliedVolts = 0.0;
        public double rightCurrentAmps = 0.0;
        public double rightVelocityRadPerSec = 0.0;
    }

    enum DriveIOOutputMode {
        VOLTAGE,
        STOP
    }

    class DriveIOOutputs {
        @AutoLogOutput(key = "Drive/Output Mode")
        public DriveIOOutputMode mode = DriveIOOutputMode.STOP;

        @AutoLogOutput(key = "Drive/Left Volts")
        public double leftVolts = 0.0;

        @AutoLogOutput(key = "Drive/Right Volts")
        public double rightVolts = 0.0;
    }

    default void updateInputs(DriveIOInputs inputs) {}

    default void applyOutputs(DriveIOOutputs outputs) {}
}
