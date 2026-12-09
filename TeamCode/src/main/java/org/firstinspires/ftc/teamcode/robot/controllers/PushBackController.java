package org.firstinspires.ftc.teamcode.robot.controllers;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

public class PushBackController {
    private ServoImplEx pbServo = null;

    public static double pbOff = 0.05;
    public static double pbOn = 0.79;

    public void initialize(HardwareMap hardwareMap,String pushbackServoName,boolean initPose){
        pbServo = hardwareMap.get(ServoImplEx.class,pushbackServoName);
        pbServo.setPwmRange(new PwmControl.PwmRange(500, 2500));

        if(initPose){
            pbServo.setPosition(pbOn);
        }
    }
    public void setPbServo(boolean isDelayed){
        if(isDelayed){
            pbServo.setPosition(pbOn);
        }else{
            pbServo.setPosition(pbOff);
        }
    }
}