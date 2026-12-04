package org.firstinspires.ftc.teamcode.robot.bigDih;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.robot.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.robot.commands.SpinNRumbleCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.StopperSubsystem;

@Disabled
@TeleOp(name = "Shooter Intake Test", group = "test")
public class ShooterIntakeTest extends CommandOpMode {

    @Override
    public void initialize() {
        GamepadEx driver = new GamepadEx(gamepad1);

        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap, telemetry);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);

        schedule(new RunCommand(driver::readButtons));

        new GamepadButton(driver, GamepadKeys.Button.A)
                .toggleWhenPressed(new SpinNRumbleCommand(shooter, gamepad1));

    }
}
