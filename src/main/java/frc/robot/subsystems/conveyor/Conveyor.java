package frc.robot.subsystems.conveyor;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.conveyor.ConveyorIO.ConveyorIOOutputMode;
import frc.robot.subsystems.conveyor.ConveyorIO.ConveyorIOOutputs;
import org.littletonrobotics.junction.Logger;

/** Single-motor conveyor belt that carries balls up to the turret feeder. */
public class Conveyor extends SubsystemBase {
    private final ConveyorIO io;
    private final ConveyorIOInputsAutoLogged inputs = new ConveyorIOInputsAutoLogged();
    private final ConveyorIOOutputs outputs = new ConveyorIOOutputs();

    public Conveyor(ConveyorIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Read
        io.updateInputs(inputs);
        Logger.processInputs("Conveyor", inputs);

        // Process
        if (DriverStation.isDisabled()) {
            stopOutputs();
        }

        // Write
        io.applyOutputs(outputs);
    }

    private void setVoltage(double volts) {
        outputs.mode = ConveyorIOOutputMode.VOLTAGE;
        outputs.voltageOutput = volts;
    }

    private void stopOutputs() {
        outputs.mode = ConveyorIOOutputMode.STOP;
        outputs.voltageOutput = 0.0;
    }

    public Command feed() {
        return startEnd(() -> setVoltage(ConveyorConstants.FEED_VOLTS), this::stopOutputs)
                .withName("Conveyor Feed");
    }

    public Command reverse() {
        return startEnd(() -> setVoltage(ConveyorConstants.REVERSE_VOLTS), this::stopOutputs)
                .withName("Conveyor Reverse");
    }

    public Command stop() {
        return runOnce(this::stopOutputs).withName("Conveyor Stop");
    }
}
