package frc.robot.subsystems.indexer;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ScheduleCommand;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.indexer.IndexerIO.IndexerIOOutputMode;
import frc.robot.subsystems.indexer.IndexerIO.IndexerIOOutputs;

public class Indexer extends SubsystemBase {
    private final IndexerIO io;
    private final IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();
    private final IndexerIOOutputs outputs = new IndexerIOOutputs();

    public Indexer(IndexerIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Indexer", inputs);
        io.applyOutputs(outputs);
    }
    public void applyOutputs(){
        io.applyOutputs(outputs);
    }

    public Command stop() {
        outputs.mode = IndexerIOOutputMode.STOP;
    }
    public Command run() {
        outputs.mode = IndexerIOOutputMode.VOLTAGE;
        outputs.voltageOutput = 8.0;
    }
    

}