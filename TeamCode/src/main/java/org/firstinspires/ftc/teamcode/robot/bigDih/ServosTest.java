package org.firstinspires.ftc.teamcode.robot.bigDih;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.constants.TurretConstants;

@Config
@TeleOp
public class ServosTest extends OpMode {

    private ServoImplEx turret;
    public static double pose = 0.5;
    @Override
    public void init(){
        turret = hardwareMap.get(ServoImplEx.class, "turret");
        turret.setPwmRange(new PwmControl.PwmRange(500, 2500    ));
    }

    @Override
    public void loop(){
        turret.setPosition(pose);
    }
}
