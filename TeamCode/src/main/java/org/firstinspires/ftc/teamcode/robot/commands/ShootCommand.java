package org.firstinspires.ftc.teamcode.robot.commands;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.subsystems.*;

public class ShootCommand extends CommandBase {

    private final ShooterSubsystem shooter;
    private final IntakeSubsystem intake;
    private final StopperSubsystem stopper;
    private final long intakeOffBeforeMs;
    private final double readyTolerance;

    private final ElapsedTime timer = new ElapsedTime();
    private boolean openedByUs;
    private boolean wasSpinning;
    private boolean stopperOpened;
    private boolean readyToFeed;

    public ShootCommand(ShooterSubsystem shooter, IntakeSubsystem intake, StopperSubsystem stopper) {
        this(shooter, intake, stopper, 0);
    }

    public ShootCommand(ShooterSubsystem shooter, IntakeSubsystem intake, StopperSubsystem stopper,
                        long intakeOffBeforeMs) {
        this(shooter, intake, stopper, intakeOffBeforeMs, -1);
    }

    public static ShootCommand feedOnly(IntakeSubsystem intake, StopperSubsystem stopper) {
        return new ShootCommand(null, intake, stopper, 0, -1);
    }

    public static ShootCommand whenReady(ShooterSubsystem shooter, IntakeSubsystem intake,
                                         StopperSubsystem stopper, double readyTolerance) {
        return new ShootCommand(shooter, intake, stopper, 0, readyTolerance);
    }

    private ShootCommand(ShooterSubsystem shooter, IntakeSubsystem intake, StopperSubsystem stopper,
                         long intakeOffBeforeMs, double readyTolerance) {
        this.shooter = shooter;
        this.intake = intake;
        this.stopper = stopper;
        this.intakeOffBeforeMs = intakeOffBeforeMs;
        this.readyTolerance = readyTolerance;
        addRequirements(intake, stopper);
    }

    private boolean gated() {
        return readyTolerance >= 0;
    }

    @Override
    public void initialize() {
        if (shooter != null) {
            wasSpinning = shooter.isSpinning();
            shooter.setSpinning(true);
        }

        openedByUs = !stopper.isOpen();
        stopperOpened = false;
        readyToFeed = false;
        timer.reset();

        if (intakeOffBeforeMs > 0 || gated()) {
            intake.setPower(0);
        } else {
            openStopper();
        }
    }

    private void openStopper() {
        if (openedByUs) stopper.setOpen(true);
        stopperOpened = true;
        readyToFeed = !openedByUs;
        timer.reset();
    }

    @Override
    public void execute() {
        if (!stopperOpened) {
            intake.setPower(0);
            boolean waited = timer.milliseconds() >= intakeOffBeforeMs;
            boolean ready = !gated() || shooter == null || shooter.isReady(readyTolerance);
            if (waited && ready) openStopper();
            return;
        }
        if (!readyToFeed && timer.milliseconds() >= RobotConstants.stopperOpenTimeMs) {
            readyToFeed = true;
        }
        if (readyToFeed) {
            intake.setPower(RobotConstants.intakePower * RobotConstants.shootIntakeCoeff);
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        intake.setPower(0);
        if (openedByUs) stopper.setOpen(false);
        if (shooter != null) shooter.setSpinning(wasSpinning);
    }
}
