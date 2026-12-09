package org.firstinspires.ftc.teamcode.constants;

import com.qualcomm.robotcore.hardware.Gamepad;

import java.util.function.BooleanSupplier;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.robot.commands.*;
import org.firstinspires.ftc.teamcode.robot.controllers.TurretController;
import org.firstinspires.ftc.teamcode.robot.subsystems.*;
import org.firstinspires.ftc.teamcode.robot.utils.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.utils.auto.FieldPositions;

public final class TeleOpBinds {

    public TeleOpBinds(GamepadEx driver,
                       Gamepad geypad,
                       TeleOpDriveSubsystem drive,
                       ShooterSubsystem shooter,
                       IntakeSubsystem intake,
                       StopperSubsystem stopper,
                       TurretSubsystem turret,
                       PushBackSubsystem pushBack,
                       BooleanSupplier isActive) {
        CommandScheduler.getInstance().schedule(new RunCommand(driver::readButtons));

        Trigger active = new Trigger(isActive);

        new GamepadButton(driver, GamepadKeys.Button.X).and(active)
                .whenActive(new InstantCommand(stopper::toggle));

        new GamepadButton(driver, GamepadKeys.Button.A).and(active)
                .toggleWhenActive(new SpinNRumbleCommand(shooter, geypad));

        new Trigger(() -> geypad.right_trigger > 0.15).and(active)
                .whileActiveOnce(ShootCommand.feedOnly(intake, stopper));

        new Trigger(() -> geypad.right_bumper).and(active)
                .whileActiveOnce(new IntakeCommand(intake, stopper, RobotConstants.intakePower));

        new Trigger(() -> geypad.dpad_up).and(active)
                .whileActiveOnce(new IntakeCommand(intake, stopper, RobotConstants.outtakePower));

        new GamepadButton(driver, GamepadKeys.Button.DPAD_DOWN).and(active)
                .whenActive(new InstantCommand(pushBack::toggle));

        new Trigger(() -> geypad.options)
                .whenActive(new SequentialCommandGroup(
                        new InstantCommand(drive::resetPinpoint),
                        new WaitCommand((long) RobotConstants.pinpointRecalibrateMs),
                        new InstantCommand(() -> {
                            if (PoseStorage.has()) {
                                drive.setPose(PoseStorage.get());
                                turret.aimAtNearestSide();
                                geypad.rumble(0.5, 0.5, 200);
                            } else {
                                geypad.rumbleBlips(3);
                            }
                        })
                ));

        new GamepadButton(driver, GamepadKeys.Button.BACK)
                .whenPressed(new SequentialCommandGroup(
                        new InstantCommand(drive::recalibrateImu),
                        new WaitCommand((long) RobotConstants.pinpointRecalibrateMs),
                        new InstantCommand(() -> {
                            drive.setPose(FieldPositions.reset_pose());
                            turret.aimAtNearestSide();
                            geypad.rumble(0.5, 0.5, 200);
                        })
                ));
        new GamepadButton(driver, GamepadKeys.Button.X).and(active)
                .whenActive(new InstantCommand(() -> turret.holdFieldAngle(TurretConstants.fieldAngleLeft)));

        new GamepadButton(driver, GamepadKeys.Button.B).and(active)
                .whenActive(new InstantCommand(() -> turret.holdFieldAngle(TurretConstants.fieldAngleRight)));

        new GamepadButton(driver, GamepadKeys.Button.Y).and(active)
                .whenActive(new InstantCommand(() -> {
                    turret.toggleMode();
                    if (turret.getMode() == TurretController.Mode.FIELD_TARGET) {
                        geypad.rumble(150);
                    } else {
                        geypad.rumbleBlips(2);
                    }
                }));

    }
}