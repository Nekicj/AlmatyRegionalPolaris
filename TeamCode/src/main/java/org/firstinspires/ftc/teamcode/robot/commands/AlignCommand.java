package org.firstinspires.ftc.teamcode.robot.commands;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.constants.RobotConstants.AprilTagGroup;
import org.firstinspires.ftc.teamcode.robot.controllers.LimeLightController;
import org.firstinspires.ftc.teamcode.robot.subsystems.LimeLightSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.TeleOpDriveSubsystem;

public class AlignCommand extends CommandBase {

    private final TeleOpDriveSubsystem drive;
    private final LimeLightSubsystem limelight;
    private final Gamepad gamepad;

    public AlignCommand(TeleOpDriveSubsystem drive,
                        LimeLightSubsystem limelight,
                        Gamepad gamepad) {
        this.drive = drive;
        this.limelight = limelight;
        this.gamepad = gamepad;
        addRequirements(drive);
    }

    @Override
    public void execute() {
        double strafe  = gamepad.left_stick_x;
        double forward = -gamepad.left_stick_y;

        LimeLightController.TagTarget t =
                limelight.getBestTarget(AprilTagGroup.ownAll ());

        if (t == null) {
            drive.drive(strafe, forward, 0);
            return;
        }

        double turn = 0;
        if (Math.abs(t.tx) > RobotConstants.alignDeadbandDeg) {
            turn = RobotConstants.alignTurnSign
                    * RobotConstants.alignKp
                    * t.tx;
            turn = Math.max(-RobotConstants.alignMaxTurn,
                    Math.min(RobotConstants.alignMaxTurn, turn));
        }

        drive.drive(strafe, forward, turn);
    }
}