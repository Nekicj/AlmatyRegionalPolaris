
package org.firstinspires.ftc.teamcode.robot.bigDih;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Config
@TeleOp(name = "shooterTest", group = "1")
public class shooterTest extends OpMode {
    private DcMotor left = null;
    private DcMotor right = null;

    public static double speed = 0.5;

    @Override
    public void init() {
        left = hardwareMap.get(DcMotor.class,"shooter1");
        right = hardwareMap.get(DcMotor.class,"shooter1");
        right.setDirection(DcMotorSimple.Direction.REVERSE);

    }

    @Override
    public void loop() {
        left.setPower(speed);
        right .setPower(speed);

        if(gamepad1.rightBumperWasPressed()){
            speed +=0.05;
        }else if(gamepad1.leftBumperWasPressed()){
            speed += 0.05;
        }

        if(gamepad1.rightTriggerWasPressed()){
            speed -=0.05;
        }else if(gamepad1.leftTriggerWasPressed()){
            speed -= 0.05;
        }
        telemetry.addData("left", speed);
        telemetry.addData("right",speed);
        telemetry.update();
    }
}