package org.firstinspires.ftc.teamcode.robot.controllers;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

public class StopperController {
    private ServoImplEx stopper = null;

    public static double stopperOff = 0.76;
    public static double stopperOn = 0.89;

    public void initialize(HardwareMap hardwareMap,String stopperHardwareMapName,boolean initPose){
        stopper = hardwareMap.get(ServoImplEx.class,stopperHardwareMapName);
        stopper.setPwmRange(new PwmControl.PwmRange(500, 2500));

        if(initPose){
            stopper.setPosition(stopperOn);
        }
    }
    public void setStopper(boolean isStop){
        if(isStop){
            stopper.setPosition(stopperOn);

        }else{
            stopper.setPosition(stopperOff);
        }
    }
}