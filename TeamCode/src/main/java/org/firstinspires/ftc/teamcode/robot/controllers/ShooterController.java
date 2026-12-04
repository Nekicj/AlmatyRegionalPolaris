package org.firstinspires.ftc.teamcode.robot.controllers;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;

import dev.frozenmilk.dairy.cachinghardware.CachingDcMotorEx;

public class ShooterController {

    private FlywheelController flywheel;
    private CachingDcMotorEx motor2;
    private Servo hood;
    private double hoodPosition = ShooterConstants.fixedHood;

    public void initialize(HardwareMap hardwareMap, String motor1Name, String motor2Name) {
        VoltageSensor voltageSensor = hardwareMap.voltageSensor.iterator().next();

        CachingDcMotorEx motor1 =
                new CachingDcMotorEx(hardwareMap.get(DcMotorEx.class, motor1Name));
        motor2 = new CachingDcMotorEx(hardwareMap.get(DcMotorEx.class, motor2Name));
        hood = hardwareMap.get(Servo.class, "hood");
        hood.setPosition(hoodPosition);

        motor1.setDirection(DcMotorSimple.Direction.FORWARD);
        motor2.setDirection(DcMotorSimple.Direction.REVERSE);

        flywheel = new FlywheelController(motor1, motor2, voltageSensor, false);
    }

    public void setShooterVelocity(double velocity) {
        flywheel.setTarget(velocity);
    }

    public void setOpenLoopPower(double power) {
        flywheel.setOpenLoop(power);
    }

    public void setHoodPosition(double pos) {
        hoodPosition = Math.max(ShooterConstants.hoodMin, Math.min(ShooterConstants.hoodMax, pos));
    }

    public void update() {
        flywheel.update();
        motor2.setPower(flywheel.getPower());
        hood.setPosition(hoodPosition);
    }

    public boolean isReadyToShoot(double tolerance) {
        return flywheel.isReady(tolerance);
    }

    public double getCurrentVelocity() {
        return flywheel.getCurrentVelocity();
    }

    public double getTargetVelocityRPM() {
        return flywheel.getTargetVelocity();
    }

    public double getHoodPosition() {
        return hoodPosition;
    }

    public double getPower() {
        return flywheel.getPower();
    }

    public double getRawVelocity() {
        return flywheel.getRawVelocity();
    }

    public double getBatteryVoltage() {
        return flywheel.getBatteryVoltage();
    }

    public void showTelemetry(Telemetry telemetry) {
        telemetry.addLine("=== Shooter ===");
        telemetry.addData("Target / Current", "%.0f / %.0f",
                flywheel.getTargetVelocity(),
                flywheel.getCurrentVelocity());
        telemetry.addData("Hood", "%.3f", hoodPosition);
        telemetry.addData("Ready to Shoot", isReadyToShoot(ShooterConstants.readyTolerance) ? "YES" : "NO");
        telemetry.addData("Flywheel Power", "%.2f", flywheel.getPower());
        telemetry.update();
    }
}
