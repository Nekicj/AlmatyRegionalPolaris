package org.firstinspires.ftc.teamcode.robot.bigDih;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.robot.controllers.IntakeController;
import org.firstinspires.ftc.teamcode.robot.controllers.ShooterController;
import org.firstinspires.ftc.teamcode.robot.utils.Hubs;

@TeleOp(name = "Shooter Testttttt", group = "test")
public class ShooterIntakeNoStopperTest extends OpMode {

    private ShooterController shooter;
    private IntakeController intake;
    private VoltageSensor voltageSensor;
    private Telemetry tele;

    private boolean spin = false;
    private boolean prevA, prevUp, prevDown, prevLeft, prevRight;

    @Override
    public void init() {
        Hubs.enableBulkCaching(hardwareMap);
        tele = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        intake = new IntakeController();
        intake.initialize(hardwareMap, "intake1", "intake2");

        shooter = new ShooterController();
        shooter.initialize(hardwareMap, "shooter1", "shooter2");
    }

    @Override
    public void loop() {
        if (gamepad1.a && !prevA) spin = !spin;
        if (gamepad1.dpad_up && !prevUp) ShooterConstants.tuneVelocity += ShooterConstants.tuneVelocityStep;
        if (gamepad1.dpad_down && !prevDown) ShooterConstants.tuneVelocity = Math.max(0, ShooterConstants.tuneVelocity - ShooterConstants.tuneVelocityStep);
        if (gamepad1.dpad_right && !prevRight) ShooterConstants.tuneHood += ShooterConstants.tuneHoodStep;
        if (gamepad1.dpad_left && !prevLeft) ShooterConstants.tuneHood -= ShooterConstants.tuneHoodStep;
        prevA = gamepad1.a;
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;
        prevLeft = gamepad1.dpad_left;
        prevRight = gamepad1.dpad_right;

        boolean shooting = gamepad1.left_trigger > 0.15;

        String intakeState;
        if (shooting) {
            intake.shooting();
            intakeState = "SHOOTING";
        } else if (gamepad1.right_bumper) {
            intake.intake();
            intakeState = "INTAKE";
        } else if (gamepad1.left_bumper) {
            intake.outtake();
            intakeState = "OUTTAKE";
        } else {
            intake.stop();
            intakeState = "OFF";
        }

        double target = (spin || shooting) ? ShooterConstants.tuneVelocity : 0;
        shooter.setShooterVelocity(target);
        shooter.setHoodPosition(ShooterConstants.tuneHood);
        shooter.update();

        double velocity = shooter.getCurrentVelocity();

        tele.addData("spin", spin);
        tele.addData("target", target);
        tele.addData("velocity", velocity);
        tele.addData("error", target - velocity);
        tele.addData("hood", shooter.getHoodPosition());
        tele.addData("ready", target > 0 && shooter.isReadyToShoot(ShooterConstants.readyTolerance));
        tele.addData("intake", intakeState);
        intake.showTelemetry(tele);
        tele.addData("battery", voltageSensor.getVoltage());
        tele.addData("kS / kV / kPUp / kPDown / kI", "%.3f / %.5f / %.4f / %.4f / %.5f",
                ShooterConstants.kS, ShooterConstants.kV, ShooterConstants.kPUp,
                ShooterConstants.kPDown, ShooterConstants.kI);
        tele.addData("raw velocity", shooter.getRawVelocity());
        tele.addLine();
        tele.addLine("A: spin on/off | LT: shoot | RB: intake | LB: outtake");
        tele.addLine("dpad up/down: velocity | dpad left/right: hood");
        tele.update();
    }

    @Override
    public void stop() {
        intake.stop();
        shooter.setShooterVelocity(0);
        shooter.update();
    }
}
