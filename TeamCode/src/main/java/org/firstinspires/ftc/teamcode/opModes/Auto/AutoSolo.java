package org.firstinspires.ftc.teamcode.opModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.robot.containers.Auto.AutoCycleSoloCleanAuto;
import org.firstinspires.ftc.teamcode.robot.utils.Alliance;

@Autonomous(name = "Auto Solo", group = "1")
public class AutoSolo extends CommandOpMode {

    private AutoCycleSoloCleanAuto robot;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private boolean started = false;
    private boolean parking = false;
    private boolean disabled = false;

    @Override
    public void initialize() {
        Alliance.set(Alliance.BLUE);
        robot = new AutoCycleSoloCleanAuto(hardwareMap, telemetry);
        schedule(robot.getAutonomousCommand());
    }

    @Override
    public void run() {
        if (!started) {
            matchTimer.reset();
            started = true;
        }

        double t = matchTimer.seconds();
        double end = AutoConstants.autoDurationSec;

        if (!parking && !disabled && t >= end - AutoConstants.parkBeforeEndSec) {
            parking = true;
            CommandScheduler.getInstance().cancelAll();
            schedule(robot.getParkCommand());
        }

        if (!disabled && t >= end) {
            disabled = true;
            CommandScheduler.getInstance().cancelAll();
            robot.disableRobot();
        }

        telemetry.addData("auto time", "%.1f / %.1f", t, end);
        telemetry.addData("auto state", disabled ? "DISABLED (odometry only)" : parking ? "PARKING" : "RUNNING");

        super.run();
    }
}
