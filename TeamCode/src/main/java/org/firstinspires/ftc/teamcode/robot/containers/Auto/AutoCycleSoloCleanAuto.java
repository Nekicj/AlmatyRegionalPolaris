package org.firstinspires.ftc.teamcode.robot.containers.Auto;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.robot.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.robot.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.robot.commands.WiggleCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.PushBackSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.StopperSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.robot.utils.auto.AutoPaths;
import org.firstinspires.ftc.teamcode.robot.utils.auto.FieldPositions;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.robot.pedro.Constants;

import java.util.function.Supplier;
import org.firstinspires.ftc.teamcode.robot.utils.Hubs;

public final class AutoCycleSoloCleanAuto {

    private final DriveSubsystem drive;
    private final ShooterSubsystem shooter;
    private final IntakeSubsystem intake;
    private final StopperSubsystem stopper;
    private final TurretSubsystem turret;
    private final PushBackSubsystem pbSubsystem;

    public AutoCycleSoloCleanAuto(HardwareMap hardwareMap, Telemetry telemetry) {
        Hubs.enableBulkCaching(hardwareMap);
        drive   = new DriveSubsystem(hardwareMap, FieldPositions.start(), telemetry);
        turret = new TurretSubsystem(hardwareMap, telemetry, "turret",
                drive::getX, drive::getY, drive::getHeading, drive::getAngularVelocity);
        turret.aimAtNearestSide();
        turret.periodic();
        shooter = new ShooterSubsystem(hardwareMap, telemetry, turret::getDistanceToTarget);
        intake  = new IntakeSubsystem(hardwareMap);
        stopper = new StopperSubsystem(hardwareMap);
        pbSubsystem = new PushBackSubsystem(hardwareMap);
        pbSubsystem.closis();
    }

    public Command getAutonomousCommand() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> shooter.setSpinning(true)),
                new InstantCommand(intake::on),
                follow("START -> SCORE_RIGHT", AutoPaths::startToScoreRight),
                shootWhenReady(),

                follow("SCORE_RIGHT -> HUMAN_TO_TAKE", AutoPaths::scoreRightToHumanToTake),
                takeHuman("HUMAN_TO_TAKE -> HUMAN_TAKE (slow)", AutoPaths::humanToTakeToHumanTake),

                new ParallelCommandGroup(
                        followLong("HUMAN_DANCING -> HUMAN_TO_FLOWER_1 (reversed) -> SCORE_LEFT", AutoPaths::humanDancingToScoreLeft),
                        atSegment(1, () -> {
                            pbSubsystem.setOpen(true);
                            shooter.setSpinning(true);
                        })
                ),
                shootWhenReady(),

                follow("SCORE_LEFT -> TO_FLOWER_LEFT", AutoPaths::scoreLeftToToFlowerLeft),
                take("TO_FLOWER_LEFT -> FLOWER_LEFT (slow)", AutoPaths::toFlowerLeftToFlowerLeft, AutoConstants.flowerIntakeMs),
                follow("FLOWER_LEFT -> TO_FLOWER_LEFT", AutoPaths::flowerLeftToToFlowerLeft),

                new InstantCommand(() -> shooter.setSpinning(true)),
                follow("TO_FLOWER_LEFT -> SCORE_LEFT", AutoPaths::toFlowerLeftToScoreLeft),
                new InstantCommand(() -> pbSubsystem.setOpen(false)),
                shootWhenReady(),

                new ParallelCommandGroup(
                        followLong("SCORE_LEFT -> SCORE_LEFT_TO_FLOWER_BOTTOM (tangent) -> TO_FLOWER_BOTTOM", AutoPaths::scoreLeftToToFlowerBottom),
                        atSegment(1, () -> pbSubsystem.setOpen(true))
                ),
                take("TO_FLOWER_BOTTOM -> FLOWER_BOTTOM (slow)", AutoPaths::toFlowerBottomToFlowerBottom, AutoConstants.flowerIntakeMs),
                follow("FLOWER_BOTTOM -> TO_FLOWER_BOTTOM", AutoPaths::flowerBottomToToFlowerBottom),

                new ParallelCommandGroup(
                        followLong("TO_FLOWER_BOTTOM -> HUMAN_TO_FLOWER_1 (tangent) -> SCORE_LEFT", AutoPaths::toFlowerBottomToScoreLeft),
                        atSegment(1, () -> {
                            pbSubsystem.setOpen(false);
                            shooter.setSpinning(true);
                        })
                ),
                shootWhenReady(),

                follow("SCORE_LEFT -> PARK", AutoPaths::scoreLeftToParkPose)
        );
    }

    public Command getParkCommand() {
        return new SequentialCommandGroup(
                new InstantCommand(intake::off),
                new InstantCommand(() -> shooter.setSpinning(false)),
                follow("-> PARK (time)", () -> AutoPaths.toPark(drive.getPose()))
        );
    }

    public void disableRobot() {
        Constants.foresightConfig.maxPathSpeed.set(ForesightConfig.Constraint.NONE);
        drive.stop();
        shooter.setEnabled(false);
        intake.setPower(0);
        turret.setEnabled(false);
    }

    private Command follow(String name, Supplier<Path> path) {
        return followAtSpeed(name, path, ForesightConfig.Constraint.NONE);
    }

    private Command followSlow(String name, Supplier<Path> path) {
        return followAtSpeed(name, path, AutoConstants.slowSpeed);
    }

    private Command followLong(String name, Supplier<Path> path) {
        return followAtSpeed(name, path, ForesightConfig.Constraint.NONE, AutoConstants.longPathTimeoutMs);
    }

    private Command atSegment(int index, Runnable action) {
        int[] startCount = new int[1];
        return new SequentialCommandGroup(
                new InstantCommand(() -> startCount[0] = drive.getPathCount()),
                new WaitUntilCommand(() -> drive.getPathCount() > startCount[0]),
                new WaitUntilCommand(() -> drive.getPathIndex() >= index || !drive.isBusy()),
                new InstantCommand(action)
        );
    }

    private Command followAtSpeed(String name, Supplier<Path> path, double speed) {
        return followAtSpeed(name, path, speed, AutoConstants.pathTimeoutMs);
    }

    private Command followAtSpeed(String name, Supplier<Path> path, double speed, long timeoutMs) {
        return new SequentialCommandGroup(
                new InstantCommand(() -> Constants.foresightConfig.maxPathSpeed.set(speed)),
                new ParallelRaceGroup(
                        new FollowPathCommand(drive, path, name),
                        new WaitCommand(timeoutMs)
                ),
                new InstantCommand(() -> Constants.foresightConfig.maxPathSpeed.set(ForesightConfig.Constraint.NONE))
        );
    }

    private Command take(String name, Supplier<Path> path, long holdMs) {
        return new SequentialCommandGroup(
                approachWithIntake(name, path),
                new ConditionalCommand(
                        new WaitCommand(holdMs),
                        new InstantCommand(),
                        () -> !drive.isBusy()
                )
        );
    }

    private Command takeHuman(String name, Supplier<Path> path) {
        return new SequentialCommandGroup(
                approachWithIntake(name, path),
                new ConditionalCommand(
                        new WaitCommand(AutoConstants.humanIntakeMs),
                        new InstantCommand(),
                        () -> !drive.isBusy()
                ),
                follow("HUMAN_TAKE -> HUMAN_DANCING", AutoPaths::humanTakeToHumanDancing),
                new WiggleCommand(drive, AutoConstants.humanWiggleDeg,
                        AutoConstants.humanWiggleHalfPeriodMs, AutoConstants.humanDanceMs)
        );
    }

    private Command approachWithIntake(String name, Supplier<Path> path) {
        return new SequentialCommandGroup(
                new InstantCommand(intake::on),
                new ParallelRaceGroup(
                        followSlow(name, path),
                        new WaitCommand(AutoConstants.intakeApproachTimeoutMs)
                ),
                new InstantCommand(() -> Constants.foresightConfig.maxPathSpeed.set(ForesightConfig.Constraint.NONE))
        );
    }

    private Command shootWhenReady() {
        return new SequentialCommandGroup(
                new InstantCommand(intake::off),
                new InstantCommand(() -> shooter.setSpinning(true)),
                new ParallelRaceGroup(
                        new WaitUntilCommand(shooter::isReady),
                        new WaitCommand(AutoConstants.spinUpTimeoutMs)
                ),
                new ParallelRaceGroup(
                        new ShootCommand(shooter, intake, stopper),
                        new WaitCommand(AutoConstants.shootTimeMs)
                ),
                new InstantCommand(() -> shooter.setSpinning(false)),
                new InstantCommand(intake::on)
        );
    }
}