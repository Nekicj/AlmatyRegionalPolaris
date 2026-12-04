package org.firstinspires.ftc.teamcode.robot.bigDih;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.controllers.InfiniteTurretController;

@Config
@TeleOp(name = "Infinite Turret Test", group = "tuning")
public class InfiniteTurretTest extends OpMode {

    public static String servoName = "turret";
    public static String encoderName = "turretEncoder";

    public static boolean turretEnabled = true;
    public static double targetAngleDeg = 0;

    public static boolean stepTest = false;
    public static double stepA = -90;
    public static double stepB = 90;
    public static double stepPeriodSec = 2;

    private InfiniteTurretController turret;
    private Telemetry tele;
    private final ElapsedTime stepTimer = new ElapsedTime();

    private boolean prevA;

    @Override
    public void init() {
        tele = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        turret = new InfiniteTurretController();
        turret.initialize(hardwareMap, servoName, encoderName);
        turret.setMode(InfiniteTurretController.Mode.ROBOT_ANGLE);
    }

    @Override
    public void start() {
        stepTimer.reset();
    }

    @Override
    public void loop() {
        if (gamepad1.a && !prevA) turret.rezero();
        prevA = gamepad1.a;

        double target = targetAngleDeg;
        if (stepTest) {
            double period = stepPeriodSec <= 0 ? 1 : stepPeriodSec;
            target = (stepTimer.seconds() % (2 * period)) < period ? stepA : stepB;
        }

        turret.setEnabled(turretEnabled);
        turret.setRobotAngle(target);
        turret.update(0, 0, 0, 0);

        tele.addData("target", turret.getTargetAngleDeg());
        tele.addData("turret", turret.getTurretAngleDeg());
        tele.addData("error", turret.getErrorDeg());
        tele.addData("power", turret.getPower());
        tele.addData("turret vel", turret.getTurretVelDeg());
        tele.addData("turret continuous", turret.getTurretAngleContinuousDeg());
        tele.addData("enc voltage", turret.getEncoder().getVoltage());
        tele.addData("at target", turret.atTarget());
        tele.update();
    }

    @Override
    public void stop() {
        turret.setPower(0);
    }
}
