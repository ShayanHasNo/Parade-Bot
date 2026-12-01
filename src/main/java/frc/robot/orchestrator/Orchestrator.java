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
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/**
 * The only place commands are made. Subsystems expose void actions; this class turns them into
 * commands, either simple (one action) or complex (several subsystems together).
 *
 * <p>Rules for every command here:
 *
 * <ul>
 *   <li>It requires every subsystem it calls actions on.
 *   <li>It leaves those subsystems safe (stop or hold) when it ends or is cancelled, because a
 *       request stays in effect after the command that wrote it is gone.
 *   <li>Actions whose values change every loop are re-called every loop ({@code runEnd}).
 * </ul>
 *
 * <p>This class also has a periodic step: it reads vision and drive (constructed first, so their
 * periodics already ran this loop) and computes one {@link ShotSolution} per loop. No command
 * requires the orchestrator itself.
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

    // ================================================================ simple commands (one action)

    public Command arcadeDrive(DoubleSupplier speed, DoubleSupplier rotation) {
        return Commands.runEnd(
                        () -> drive.arcadeDrive(speed.getAsDouble(), rotation.getAsDouble()), drive::stop, drive)
                .withName("Arcade Drive");
    }

    public Command indexerFeed() {
        return Commands.startEnd(indexer::feed, indexer::stop, indexer).withName("Indexer Feed");
    }

    public Command indexerReverse() {
        return Commands.startEnd(indexer::reverse, indexer::stop, indexer).withName("Indexer Reverse");
    }

    public Command conveyorFeed() {
        return Commands.startEnd(conveyor::feed, conveyor::stop, conveyor).withName("Conveyor Feed");
    }

    public Command conveyorReverse() {
        return Commands.startEnd(conveyor::reverse, conveyor::stop, conveyor).withName("Conveyor Reverse");
    }

    public Command turretFeederFeed() {
        return Commands.startEnd(turretFeeder::feed, turretFeeder::stop, turretFeeder)
                .withName("TurretFeeder Feed");
    }

    public Command turretFeederReverse() {
        return Commands.startEnd(turretFeeder::reverse, turretFeeder::stop, turretFeeder)
                .withName("TurretFeeder Reverse");
    }

    public Command shooterReverse() {
        return Commands.startEnd(shooter::reverse, shooter::stop, shooter).withName("Shooter Reverse");
    }

    /** Keeps the turret pointed at the (motion-compensated) target, holding its last aim if lost. */
    public Command aim() {
        return Commands.runEnd(
                        () -> turret.aimAt(shot.turretAngleRad(), shot.turretVelocityRadPerSec()),
                        turret::hold,
                        turret)
                .withName("Aim");
    }

    /** Points the turret at a fixed robot-relative angle. */
    public Command turretToAngle(double angleRad) {
        return Commands.startEnd(() -> turret.aimAt(angleRad, 0.0), turret::hold, turret)
                .withName("Turret To Angle");
    }

    /** Spins the flywheel for the current shot, keeping the last good speed if the target drops out. */
    public Command spinUp() {
        return Commands.runEnd(() -> shooter.runVelocity(lastValidShot.flywheelRadPerSec()), shooter::stop, shooter)
                .withName("Spin Up");
    }

    // ================================================================ complex commands

    /** Runs the whole ball path toward the flywheel: indexer -> conveyor -> turret feeder. */
    public Command feed() {
        return Commands.parallel(indexerFeed(), conveyorFeed(), turretFeederFeed()).withName("Feed");
    }

    /** Feeds only while {@code ready} is true (debounced), pausing whenever it drops. */
    private Command feedWhenReady(BooleanSupplier ready) {
        Trigger readyTrigger = new Trigger(ready).debounce(READY_DEBOUNCE_SECONDS, DebounceType.kRising);
        return Commands.repeatingSequence(
                Commands.waitUntil(readyTrigger), feed().until(readyTrigger.negate()));
    }

    /** Shoot on the move: aim, spin up, and feed every time the shot lines up. Hold to keep shooting. */
    public Command shoot() {
        return Commands.parallel(aim(), spinUp(), feedWhenReady(this::readyToShoot)).withName("Shoot");
    }

    /** No-vision backup: turret forward, fixed flywheel speed, feed when both are there. */
    public Command fallbackShot() {
        return Commands.parallel(
                        turretToAngle(0.0),
                        Commands.runEnd(
                                () -> shooter.runVelocity(ShooterConstants.FALLBACK_SHOT_RAD_PER_SEC),
                                shooter::stop,
                                shooter),
                        feedWhenReady(() -> turret.isAimed() && shooter.atSpeed()))
                .withName("Fallback Shot");
    }

    /** Runs everything backwards to clear a jam. */
    public Command eject() {
        return Commands.parallel(indexerReverse(), conveyorReverse(), turretFeederReverse(), shooterReverse())
                .withName("Eject");
    }

    /** Stops every mechanism (the turret holds where it is). */
    public Command stopAll() {
        return Commands.runOnce(
                        () -> {
                            indexer.stop();
                            conveyor.stop();
                            turretFeeder.stop();
                            shooter.stop();
                            turret.hold();
                        },
                        indexer,
                        conveyor,
                        turretFeeder,
                        shooter,
                        turret)
                .withName("Stop All");
    }
}
