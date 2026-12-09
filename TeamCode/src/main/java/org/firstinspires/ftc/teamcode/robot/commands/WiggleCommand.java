package org.firstinspires.ftc.teamcode.robot.commands;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.robot.subsystems.DriveSubsystem;

public class WiggleCommand extends CommandBase {

    private final DriveSubsystem drive;
    private final double amplitudeRad;
    private final double halfPeriodMs;
    private final double durationMs;

    private final ElapsedTime timer = new ElapsedTime();
    private Pose base;
    private int lastSide;

    public WiggleCommand(DriveSubsystem drive, double amplitudeDeg, double halfPeriodMs, double durationMs) {
        this.drive = drive;
        this.amplitudeRad = Math.toRadians(amplitudeDeg);
        this.halfPeriodMs = Math.max(1, halfPeriodMs);
        this.durationMs = durationMs;
        addRequirements(drive);
    }

    @Override
    public void initialize() {
        base = drive.getPose();
        lastSide = 0;
        timer.reset();
    }

    @Override
    public void execute() {
        int side = ((long) (timer.milliseconds() / halfPeriodMs)) % 2 == 0 ? 1 : -1;
        if (side != lastSide) {
            drive.hold(base.withHeading(base.heading() + side * amplitudeRad));
            lastSide = side;
        }
    }

    @Override
    public boolean isFinished() {
        return timer.milliseconds() >= durationMs;
    }

    @Override
    public void end(boolean interrupted) {
        drive.hold(base);
    }
}
