// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.orchestrator.Orchestrator;
import frc.robot.subsystems.conveyor.Conveyor;
import frc.robot.subsystems.conveyor.ConveyorIO;
import frc.robot.subsystems.conveyor.ConveyorIOSparkMax;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.drive.DriveIOSparkMax;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.indexer.IndexerIO;
import frc.robot.subsystems.indexer.IndexerIOSparkMax;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIO;
import frc.robot.subsystems.shooter.ShooterIOSparkMax;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretIO;
import frc.robot.subsystems.turret.TurretIOSparkMax;
import frc.robot.subsystems.turretfeeder.TurretFeeder;
import frc.robot.subsystems.turretfeeder.TurretFeederIO;
import frc.robot.subsystems.turretfeeder.TurretFeederIOSparkMax;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOPhotonVision;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
    private final Drive drive;
    private final Vision vision;
    private final Indexer indexer;
    private final Conveyor conveyor;
    private final TurretFeeder turretFeeder;
    private final Turret turret;
    private final Shooter shooter;
    private final Orchestrator orchestrator;

    private final CommandXboxController driverController = new CommandXboxController(0);

    public RobotContainer() {
        if (Constants.currentMode == Constants.Mode.REAL) {
            drive = new Drive(new DriveIOSparkMax());
            vision = new Vision(new VisionIOPhotonVision(VisionConstants.CAMERA_NAME));
            indexer = new Indexer(new IndexerIOSparkMax());
            conveyor = new Conveyor(new ConveyorIOSparkMax());
            turretFeeder = new TurretFeeder(new TurretFeederIOSparkMax());
            turret = new Turret(new TurretIOSparkMax());
            shooter = new Shooter(new ShooterIOSparkMax());
        } else {
            // Sim and log replay: no hardware. Replay fills inputs from the log.
            drive = new Drive(new DriveIO() {});
            vision = new Vision(new VisionIO() {});
            indexer = new Indexer(new IndexerIO() {});
            conveyor = new Conveyor(new ConveyorIO() {});
            turretFeeder = new TurretFeeder(new TurretFeederIO() {});
            turret = new Turret(new TurretIO() {});
            shooter = new Shooter(new ShooterIO() {});
        }

        // Must be created after drive and vision so its periodic sees this loop's data
        orchestrator = new Orchestrator(drive, vision, indexer, conveyor, turretFeeder, turret, shooter);

        configureBindings();
    }

    /** Bindings and default commands only use orchestrator commands, never subsystem actions. */
    private void configureBindings() {
        drive.setDefaultCommand(
                orchestrator.arcadeDrive(driverController::getLeftY, driverController::getRightY));

        // Turret always tracks the target when nothing else is using it
        turret.setDefaultCommand(orchestrator.aim());

        // Hold to shoot on the move; balls feed automatically each time the shot lines up
        driverController.rightTrigger().whileTrue(orchestrator.shoot());
        // Pre-spin the flywheel while driving into range
        driverController.rightBumper().whileTrue(orchestrator.spinUp());
        // Backup shot with the turret facing forward, for when vision is down
        driverController.y().whileTrue(orchestrator.fallbackShot());
        // Clear a jam
        driverController.leftTrigger().whileTrue(orchestrator.eject());
        driverController.b().onTrue(orchestrator.stopAll());

        // Rumble while the shot is lined up
        new Trigger(orchestrator::readyToShoot)
                .whileTrue(Commands.startEnd(
                        () -> driverController.getHID().setRumble(RumbleType.kBothRumble, 0.5),
                        () -> driverController.getHID().setRumble(RumbleType.kBothRumble, 0.0)));
    }

    public Command getAutonomousCommand() {
        return Commands.none();
    }
}
