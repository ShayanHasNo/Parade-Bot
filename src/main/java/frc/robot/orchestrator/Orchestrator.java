package frc.robot.orchestrator;

import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.conveyor.Conveyor;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.turret.Turret;
import frc.robot.subsystems.turret.TurretConstants;
import frc.robot.subsystems.turretfeeder.TurretFeeder;
import frc.robot.subsystems.vision.Vision;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/**
 * Coordinates the ball path: indexer -> conveyor -> turret feeder -> flywheel, with the turret aiming.
 *
 * <p>This is the "process" layer above the mechanisms. It has no hardware of its own; its
 * {@link #periodic()} reads the latest vision and drive data (those subsystems are constructed first,
 * so their periodics have already run this loop) and computes one {@link ShotSolution} per loop. The
 * commands below just hand that solution to the mechanisms. No command requires the orchestrator.
 */
public class Orchestrator extends SubsystemBase {
    /** How long everything must stay ready before we start feeding, to ignore one-loop blips. */
    private static final double READY_DEBOUNCE_SECONDS = 0.06;

    private final Drive drive;
    private final Vision vision;
    private final Indexer indexer;
    private final Conveyor conveyor;
    private final TurretFeeder turretFeeder;
    private final Turret turret;
    private final Shooter shooter;

    private ShotSolution shot = ShotSolution.invalid(0.0);
    private ShotSolution lastValidShot =
            new ShotSolution(false, 0.0, 0.0, ShooterConstants.FALLBACK_SHOT_RAD_PER_SEC, 0.0);

    public Orchestrator(
            Drive drive,
            Vision vision,
            Indexer indexer,
            Conveyor conveyor,
            TurretFeeder turretFeeder,
            Turret turret,
            Shooter shooter) {
        this.drive = drive;
        this.vision = vision;
        this.indexer = indexer;
        this.conveyor = conveyor;
        this.turretFeeder = turretFeeder;
        this.turret = turret;
        this.shooter = shooter;
    }

    @Override
    public void periodic() {
        double holdAngle = lastValidShot.turretAngleRad();
        shot = vision.getTargetRobotRelative()
                .map(target -> ShotCalculator.calculate(
                        target, drive.getChassisSpeeds(), TurretConstants.ROBOT_TO_TURRET, holdAngle))
                .orElse(ShotSolution.invalid(holdAngle));
        if (shot.valid()) {
            lastValidShot = shot;
        }

        Logger.recordOutput("Orchestrator/Shot/Valid", shot.valid());
        Logger.recordOutput("Orchestrator/Shot/Turret Angle Rad", shot.turretAngleRad());
        Logger.recordOutput("Orchestrator/Shot/Turret Velocity Rad Per Sec", shot.turretVelocityRadPerSec());
        Logger.recordOutput("Orchestrator/Shot/Flywheel Rad Per Sec", shot.flywheelRadPerSec());
        Logger.recordOutput("Orchestrator/Shot/Distance Meters", shot.distanceMeters());
    }

    @AutoLogOutput(key = "Orchestrator/Ready To Shoot")
    public boolean readyToShoot() {
        return shot.valid() && turret.isAimed() && shooter.atSpeed();
    }

    // ---------------------------------------------------------------- building blocks

    /** Keeps the turret pointed at the (motion-compensated) target, holding its last aim if lost. */
    public Command aim() {
        return turret.track(() -> shot.turretAngleRad(), () -> shot.turretVelocityRadPerSec()).withName("Aim");
    }

    /** Spins the flywheel for the current shot, keeping the last good speed if the target drops out. */
    public Command spinUp() {
        return shooter.runVelocity(() -> lastValidShot.flywheelRadPerSec()).withName("Spin Up");
    }

    /** Runs the whole ball path toward the flywheel. */
    public Command feed() {
        return Commands.parallel(indexer.feed(), conveyor.feed(), turretFeeder.feed()).withName("Feed");
    }

    /** Feeds only while {@code ready} is true (debounced), pausing whenever it drops. */
    private Command feedWhenReady(BooleanSupplier ready) {
        Trigger readyTrigger = new Trigger(ready).debounce(READY_DEBOUNCE_SECONDS, DebounceType.kRising);
        return Commands.repeatingSequence(
                Commands.waitUntil(readyTrigger), feed().until(readyTrigger.negate()));
    }

    // ---------------------------------------------------------------- driver-facing actions

    /** Shoot on the move: aim, spin up, and feed every time the shot lines up. Hold to keep shooting. */
    public Command shoot() {
        return Commands.parallel(aim(), spinUp(), feedWhenReady(this::readyToShoot)).withName("Shoot");
    }

    /** No-vision backup: turret forward, fixed flywheel speed, feed when both are there. */
    public Command fallbackShot() {
        return Commands.parallel(
                        turret.goToAngle(0.0),
                        shooter.runVelocity(() -> ShooterConstants.FALLBACK_SHOT_RAD_PER_SEC),
                        feedWhenReady(() -> turret.isAimed() && shooter.atSpeed()))
                .withName("Fallback Shot");
    }

    /** Runs everything backwards to clear a jam. */
    public Command eject() {
        return Commands.parallel(indexer.reverse(), conveyor.reverse(), turretFeeder.reverse(), shooter.reverse())
                .withName("Eject");
    }

    public Command stopAll() {
        return Commands.parallel(
                        indexer.stop(), conveyor.stop(), turretFeeder.stop(), shooter.stop(), turret.stop())
                .withName("Stop All");
    }
}
