package org.firstinspires.ftc.teamcode.robot.commands;

import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.robot.subsystems.DriveSubsystem;

import java.util.function.Supplier;

public class FollowPathCommand extends CommandBase {

    private final DriveSubsystem drive;
    private final Supplier<Path> pathSupplier;
    private final String name;

    public FollowPathCommand(DriveSubsystem drive, Supplier<Path> pathSupplier) {
        this(drive, pathSupplier, "path");
    }

    public FollowPathCommand(DriveSubsystem drive, Supplier<Path> pathSupplier, String name) {
        this.drive = drive;
        this.pathSupplier = pathSupplier;
        this.name = name;
        addRequirements(drive);
    }

    public FollowPathCommand(DriveSubsystem drive, Path path) {
        this(drive, () -> path);
    }

    private boolean skipped;

    @Override
    public void initialize() {
        Path path = pathSupplier.get();
        skipped = path == null;
        if (skipped) {
            drive.markSkipped(name);
        } else {
            drive.followPath(path, name);
        }
    }

    @Override
    public boolean isFinished() {
        return skipped || !drive.isBusy();
    }
}