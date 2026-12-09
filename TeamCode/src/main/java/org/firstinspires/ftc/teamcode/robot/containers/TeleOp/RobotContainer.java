package org.firstinspires.ftc.teamcode.robot.containers.TeleOp;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.constants.TeleOpBinds;
import org.firstinspires.ftc.teamcode.robot.commands.TeleOpDriveCommand;
import org.firstinspires.ftc.teamcode.robot.controllers.TurretController;
import org.firstinspires.ftc.teamcode.robot.subsystems.*;
import org.firstinspires.ftc.teamcode.robot.utils.Hubs;

public final class RobotContainer {

    private final ShooterSubsystem shooter;
    private boolean active = false;

    public RobotContainer(HardwareMap hardwareMap, Gamepad gamepad1, Telemetry telemetry) {
        this(hardwareMap, gamepad1, telemetry, false);
    }

    public RobotContainer(HardwareMap hardwareMap, Gamepad gamepad1, Telemetry telemetry, boolean tuneShooter) {
        Hubs.enableBulkCaching(hardwareMap);
        GamepadEx driver = new GamepadEx(gamepad1);

        TeleOpDriveSubsystem drive  = new TeleOpDriveSubsystem(hardwareMap,telemetry);
        TurretSubsystem turret = new TurretSubsystem(hardwareMap, telemetry, "turret",
                drive::getX, drive::getY, drive::getHeading, drive::getAngularVelocity);
        shooter                     = new ShooterSubsystem(hardwareMap, telemetry, turret::getDistanceToTarget);
        shooter.setTuneMode(tuneShooter);
        IntakeSubsystem intake      = new IntakeSubsystem(hardwareMap);
        StopperSubsystem stopper    = new StopperSubsystem(hardwareMap);
        PushBackSubsystem pushBack = new PushBackSubsystem(hardwareMap);
        turret.setMode(TurretController.Mode.FIELD_ANGLE);
        turret.setAutoSide(true);

        shooter.setEnabled(false);
        turret.setEnabled(false);

        CommandScheduler.getInstance().schedule(new RunCommand(() -> {
            if (!active && baseMoved(gamepad1)) {
                active = true;
                shooter.setEnabled(true);
                turret.setEnabled(true);
            }
            telemetry.addData("TELEOP", active ? "ACTIVE" : "STANDBY - move base to activate");
        }));

        drive.setDefaultCommand(new TeleOpDriveCommand(drive, gamepad1));
        new TeleOpBinds(driver, gamepad1, drive, shooter, intake, stopper, turret, pushBack, this::isActive);
    }

    public ShooterSubsystem getShooter() { return shooter; }

    public boolean isActive() { return active; }

    private static boolean baseMoved(Gamepad g) {
        double t = RobotConstants.activateStickThreshold;
        return Math.abs(g.left_stick_x) > t
                || Math.abs(g.left_stick_y) > t
                || Math.abs(g.right_stick_x) > t;
    }
}