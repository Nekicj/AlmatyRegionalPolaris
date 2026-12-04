package org.firstinspires.ftc.teamcode.robot.bigDih;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.RunCommand;

import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.robot.containers.TeleOp.RobotContainer;
import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterSubsystem;

@TeleOp(name = "Shot Tuner", group = "tuning")
public class ShotTuner extends CommandOpMode {

    private boolean prevUp, prevDown, prevLeft, prevRight;

    @Override
    public void initialize() {
        RobotContainer container = new RobotContainer(hardwareMap, gamepad1, telemetry, true);
        ShooterSubsystem shooter = container.getShooter();

        schedule(new RunCommand(() -> {
            if (gamepad2.dpad_up && !prevUp) ShooterConstants.tuneVelocity += ShooterConstants.tuneVelocityStep;
            if (gamepad2.dpad_down && !prevDown) ShooterConstants.tuneVelocity -= ShooterConstants.tuneVelocityStep;
            if (gamepad2.dpad_right && !prevRight) ShooterConstants.tuneHood += ShooterConstants.tuneHoodStep;
            if (gamepad2.dpad_left && !prevLeft) ShooterConstants.tuneHood -= ShooterConstants.tuneHoodStep;

            ShooterConstants.tuneVelocity = Math.max(0, ShooterConstants.tuneVelocity);
            ShooterConstants.tuneHood = Math.max(ShooterConstants.hoodMin,
                    Math.min(ShooterConstants.hoodMax, ShooterConstants.tuneHood));

            prevUp = gamepad2.dpad_up;
            prevDown = gamepad2.dpad_down;
            prevLeft = gamepad2.dpad_left;
            prevRight = gamepad2.dpad_right;

            telemetry.addLine("=== SHOT TUNER ===");
            telemetry.addData("point", "distance %.1f | velocity %.0f | hood %.3f",
                    shooter.getDistance(), ShooterConstants.tuneVelocity, ShooterConstants.tuneHood);
            telemetry.addLine("gamepad2 dpad up/down: velocity | dpad left/right: hood");
        }));
    }
}
