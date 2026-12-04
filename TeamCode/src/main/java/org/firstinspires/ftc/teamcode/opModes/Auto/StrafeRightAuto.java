package org.firstinspires.ftc.teamcode.opModes.Auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.robot.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.robot.subsystems.DriveSubsystem;

@Autonomous(name = "Strafe Right 10", group = "1")
public class StrafeRightAuto extends CommandOpMode {

    @Override
    public void initialize() {
        Pose start = new Pose(0, 0, 0);
        Pose end = new Pose(0, -10, 0);

        DriveSubsystem drive = new DriveSubsystem(hardwareMap, start, telemetry);

        schedule(new SequentialCommandGroup(
                new ParallelRaceGroup(
                        new FollowPathCommand(drive, () -> line(start, end).constant(0), "START -> STRAFE RIGHT 10"),
                        new WaitCommand(3000)
                ),
                new InstantCommand(drive::stop)
        ));
    }

    @Override
    public void run() {
        super.run();
        telemetry.update();
    }
}
