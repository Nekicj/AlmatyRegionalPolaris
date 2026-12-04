package org.firstinspires.ftc.teamcode.robot.bigDih;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.robot.subsystems.StopperSubsystem;

public final class AutoTest {

    private final DriveSubsystem drive;
    private final ShooterSubsystem shooter;
    private final IntakeSubsystem intake;
    private final StopperSubsystem stopper;

    private static final PoseFactory p = PoseFactory.degrees();

    public AutoTest(HardwareMap hardwareMap, Telemetry telemetry) {
        drive   = new DriveSubsystem(hardwareMap, new Pose(0,0,0), telemetry);
        shooter = new ShooterSubsystem(hardwareMap,telemetry);
        intake  = new IntakeSubsystem(hardwareMap);
        stopper = new StopperSubsystem(hardwareMap);

        shooter.setTargetVelocity(RobotConstants.shooterSpeedBorder);
    }

    public Command getAutonomousCommand() {
        return new SequentialCommandGroup(

                new FollowPathCommand(drive, line(new Pose(0,0,0),new Pose(24,0,0))
                                        .linear(new Pose(0,0,0),new Pose(24,0,0)))
        );
    }

    public DriveSubsystem getDrive() { return drive; }

    public Command forward(){
        return new FollowPathCommand(drive, line(new Pose(24,0,0),new Pose(30,0,0))
                .linear(new Pose(24,0,0),new Pose(30,0,0)));
    }

    public Command right(){
        return new FollowPathCommand(drive, line(new Pose(24,0,0),new Pose(24,-10,0))
                .linear(new Pose(24,0,0),new Pose(24,-10,0)));
    }
}