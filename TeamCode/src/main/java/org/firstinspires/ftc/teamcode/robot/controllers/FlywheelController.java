package org.firstinspires.ftc.teamcode.robot.controllers;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.constants.ShooterConstants;

import dev.frozenmilk.dairy.cachinghardware.CachingDcMotorEx;

public class FlywheelController {

    private final CachingDcMotorEx motor;
    private final CachingDcMotorEx secondEncoder;
    private final VoltageSensor voltageSensor;
    private final int sign;

    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double batteryVoltage = 12.5;

    private double targetVelocity = 0;
    private Double openLoopPower = null;

    private double rawVelocity = 0;
    private double filteredVelocity = 0;
    private boolean hasVelocity = false;

    private double integral = 0;
    private long lastTime = 0;
    private double lastPower = 0;

    public FlywheelController(CachingDcMotorEx motor, CachingDcMotorEx secondEncoder,
                              VoltageSensor voltageSensor, boolean reversed) {
        this.motor = motor;
        this.secondEncoder = secondEncoder;
        this.voltageSensor = voltageSensor;
        this.sign = reversed ? -1 : 1;

        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        batteryVoltage = readVoltage();
        voltageTimer.reset();
        lastTime = System.nanoTime();
    }

    public void setTarget(double velocity) {
        this.targetVelocity = velocity;
        this.openLoopPower = null;
    }

    public void setOpenLoop(double power) {
        this.openLoopPower = power;
        this.targetVelocity = 0;
    }

    public void update() {
        updateVoltage();
        updateVelocity();

        long now = System.nanoTime();
        double dt = (now - lastTime) * 1e-9;
        lastTime = now;

        if (openLoopPower != null || targetVelocity == 0) {
            integral = 0;
            apply(openLoopPower != null ? openLoopPower : 0);
            return;
        }

        double error = targetVelocity - filteredVelocity;

        double feedforward = ShooterConstants.kS + ShooterConstants.kV * targetVelocity;
        double proportional = error > 0
                ? ShooterConstants.kPUp * error
                : ShooterConstants.kPDown * error;

        if (Math.abs(error) <= ShooterConstants.iZone && dt > 0 && dt < 0.2) {
            integral += error * dt;
        } else {
            integral = 0;
        }
        double integralVolts = ShooterConstants.kI * integral;
        double maxI = ShooterConstants.iMaxVolts;
        if (integralVolts > maxI || integralVolts < -maxI) {
            integralVolts = Math.signum(integralVolts) * maxI;
            integral = ShooterConstants.kI != 0 ? integralVolts / ShooterConstants.kI : 0;
        }

        double volts = feedforward + proportional + integralVolts;
        double power = volts / batteryVoltage;
        apply(Math.max(0.0, Math.min(1.0, power)));
    }

    private void apply(double power) {
        lastPower = power;
        motor.setPower(power);
    }

    private void updateVelocity() {
        double v = Math.abs(sign * motor.getVelocity());
        if (ShooterConstants.averageEncoders && secondEncoder != null) {
            v = (v + Math.abs(secondEncoder.getVelocity())) / 2.0;
        }
        rawVelocity = v;

        double a = Math.max(0.0, Math.min(0.99, ShooterConstants.velocityFilter));
        if (!hasVelocity) {
            filteredVelocity = v;
            hasVelocity = true;
        } else {
            filteredVelocity = a * filteredVelocity + (1 - a) * v;
        }
    }

    private void updateVoltage() {
        if (voltageTimer.milliseconds() < ShooterConstants.voltageReadPeriodMs) return;
        voltageTimer.reset();
        double v = readVoltage();
        batteryVoltage = 0.7 * batteryVoltage + 0.3 * v;
    }

    private double readVoltage() {
        double v = voltageSensor.getVoltage();
        return v > 6 ? v : batteryVoltage;
    }

    public double getCurrentVelocity() { return filteredVelocity; }
    public double getRawVelocity() { return rawVelocity; }
    public double getTargetVelocity() { return targetVelocity; }
    public double getBatteryVoltage() { return batteryVoltage; }

    public boolean isReady(double tolerance) {
        if (targetVelocity == 0) return false;
        return Math.abs(filteredVelocity - targetVelocity) <= tolerance;
    }

    public double getPower() { return lastPower; }
}
