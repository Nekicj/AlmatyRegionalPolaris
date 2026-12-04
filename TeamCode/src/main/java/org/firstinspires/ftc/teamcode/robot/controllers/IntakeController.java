package org.firstinspires.ftc.teamcode.robot.controllers;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;

import dev.frozenmilk.dairy.cachinghardware.CachingDcMotorEx;

public class IntakeController {
    private CachingDcMotorEx intakeMotor2 = null;
    private CachingDcMotorEx intakeMotor1 = null;

    public void initialize(HardwareMap hardwareMap,String intakingMotor,String transferingMotor){

        intakeMotor2 = new CachingDcMotorEx(hardwareMap.get(DcMotorEx.class,intakingMotor));
        intakeMotor1 = new CachingDcMotorEx(hardwareMap.get(DcMotorEx.class,transferingMotor));

        intakeMotor2.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor1.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setIntakePower(double intakePower){
        if(intakePower < 0){
            intakeMotor2.setPower(-0.6);
        }else{
            intakeMotor2.setPower(0);
        }

        intakeMotor1.setPower(intakePower);
    }
    public void stop(){
        intakeMotor2.setPower(0);
        intakeMotor1.setPower(0);
    }
    public void intake(){
        intakeMotor1.setPower(-1);
        intakeMotor2.setPower(-0.2);
    }
    public void outtake(){
        intakeMotor2.setPower(1);
        intakeMotor1.setPower(1);
    }
    public void shooting(){
        intakeMotor1.setPower(-0.7 * RobotConstants.intakeShootingMultiplier);
        intakeMotor2.setPower(-1 * RobotConstants.intakeShootingMultiplier);
    }
    public void update(){
    }

    public double getIntakePower(){
        return intakeMotor2.getPower();
    }

    public void showTelemetry(Telemetry telemetry){
        telemetry.addData("leftIntake power", intakeMotor2.getPower());
        telemetry.addData("leftIntake amper", intakeMotor2.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("leftIntake current", intakeMotor2.getCurrentAlert(CurrentUnit.AMPS));
    }

}
