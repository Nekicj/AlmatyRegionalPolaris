package org.firstinspires.ftc.teamcode.robot.controllers;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.InfiniteTurretConstants;
import org.firstinspires.ftc.teamcode.constants.TurretConstants;
import org.firstinspires.ftc.teamcode.robot.utils.Alliance;
import org.firstinspires.ftc.teamcode.robot.utils.auto.FieldPositions;
import org.firstinspires.ftc.teamcode.robot.utils.AxonEncoder;

public class InfiniteTurretController {

    public enum Mode { FIELD_TARGET, FIELD_ANGLE, ROBOT_ANGLE }
    public enum Side { LEFT, RIGHT }

    private ServoImplEx servo;
    private AxonEncoder encoder;
    private final ElapsedTime timer = new ElapsedTime();

    private Mode mode = Mode.FIELD_TARGET;
    private double fieldAngleDeg = 0;
    private double robotAngleDeg = 0;

    private boolean autoSide = false;
    private Side side = Side.RIGHT;

    private double targetAngleDeg = 0;
    private double targetVelDeg = 0;
    private double distanceToTarget = 0;

    private double turretAngleDeg = 0;
    private double lastTurretAngleDeg = 0;
    private double turretVelDeg = 0;
    private double errorDeg = 0;
    private double lastErrorDeg = 0;
    private double power = 0;
    private boolean enabled = true;

    public void initialize(HardwareMap hardwareMap, String servoName, String encoderName) {
        servo = hardwareMap.get(ServoImplEx.class, servoName);
        servo.setPwmRange(new PwmControl.PwmRange(InfiniteTurretConstants.pwmMinUs, InfiniteTurretConstants.pwmMaxUs));

        encoder = new AxonEncoder(hardwareMap, encoderName);
        applyEncoderSettings();
        encoder.update();
        rezero();

        timer.reset();
    }

    public void rezero() {
        double offset = InfiniteTurretConstants.encoderOffsetDeg;
        encoder.setUnwrappedDeg(offset + AxonEncoder.wrap180(encoder.getRawDeg() - offset));
        turretAngleDeg = readTurretAngle();
        lastTurretAngleDeg = turretAngleDeg;
    }

    public void setMode(Mode mode) { this.mode = mode; }
    public Mode getMode() { return mode; }

    public void setFieldAngle(double deg) { fieldAngleDeg = deg; }
    public void setRobotAngle(double deg) { robotAngleDeg = deg; }

    public void setAutoSide(boolean enabled) { autoSide = enabled; }
    public boolean isAutoSide() { return autoSide; }
    public Side getSide() { return side; }

    public void setEnabled(boolean enabled) { this.enabled = enabled; }

    public void update(double robotX, double robotY, double headingRad, double angVelRadPerSec) {
        double dt = timer.seconds();
        timer.reset();

        applyEncoderSettings();
        encoder.update();
        turretAngleDeg = readTurretAngle();
        turretVelDeg = dt > 0 ? (turretAngleDeg - lastTurretAngleDeg) / dt : 0;
        lastTurretAngleDeg = turretAngleDeg;

        double trackAngleDeg = computeFieldTarget(robotX, robotY, headingRad);
        switch (mode) {
            case FIELD_TARGET:
                targetAngleDeg = trackAngleDeg;
                targetVelDeg = -Math.toDegrees(angVelRadPerSec);
                break;
            case FIELD_ANGLE:
                computeFieldAngle(headingRad, angVelRadPerSec);
                targetVelDeg = -Math.toDegrees(angVelRadPerSec);
                break;
            case ROBOT_ANGLE:
                targetAngleDeg = AxonEncoder.wrap180(robotAngleDeg);
                targetVelDeg = 0;
                break;
        }

        power = enabled ? computePower() : 0;
        setPower(power);
    }

    private double computePower() {
        double error = AxonEncoder.wrap180(targetAngleDeg - turretAngleDeg);

        double flip = 180.0 - InfiniteTurretConstants.flipHysteresisDeg;
        if (Math.abs(error) > flip && Math.abs(lastErrorDeg) > flip
                && Math.signum(error) != Math.signum(lastErrorDeg)) {
            error -= 360.0 * Math.signum(error);
        }
        errorDeg = error;
        lastErrorDeg = error;

        double out = InfiniteTurretConstants.kP * error
                + InfiniteTurretConstants.kD * (targetVelDeg - turretVelDeg)
                + InfiniteTurretConstants.kV * targetVelDeg;

        if (Math.abs(error) > InfiniteTurretConstants.toleranceDeg) {
            out += InfiniteTurretConstants.kS * Math.signum(error);
        }

        double max = InfiniteTurretConstants.maxPower;
        return Math.max(-max, Math.min(max, out));
    }

    public void setPower(double power) {
        if (InfiniteTurretConstants.servoReversed) power = -power;
        power = Math.max(-1, Math.min(1, power));
        servo.setPosition(0.5 + 0.5 * power);
    }

    private double readTurretAngle() {
        double ratio = InfiniteTurretConstants.servoDegPerTurretDeg;
        if (ratio == 0) ratio = 1;
        return (encoder.getUnwrappedDeg() - InfiniteTurretConstants.encoderOffsetDeg) / ratio;
    }

    private void applyEncoderSettings() {
        encoder.setReversed(InfiniteTurretConstants.encoderReversed);
        encoder.setVoltageRange(InfiniteTurretConstants.encoderMinVoltage, InfiniteTurretConstants.encoderMaxVoltage);
    }

    private double computeFieldTarget(double robotX, double robotY, double headingRad) {
        double tx = TurretConstants.targetX;
        double ty = TurretConstants.targetY;

        if (autoSide) {
            updateSide(robotY);
            if (side == Side.LEFT) {
                tx = FieldPositions.left_hive().x();
                ty = FieldPositions.left_hive().y();
            } else {
                tx = FieldPositions.right_hive().x();
                ty = FieldPositions.right_hive().y();
            }
        }

        double dx = Alliance.mirrorX(tx) - robotX;
        double dy = Alliance.mirrorY(ty) - robotY;

        distanceToTarget = Math.hypot(dx, dy);

        double absoluteAngle = Math.atan2(dy, dx);
        return AxonEncoder.wrap180(Math.toDegrees(absoluteAngle - headingRad) + TurretConstants.aimOffsetDeg);
    }

    private void updateSide(double robotY) {
        double blueY = Alliance.mirrorY(robotY);
        double split = (FieldPositions.right_hive().y() + FieldPositions.left_hive().y()) / 2.0;
        double h = TurretConstants.sideHysteresis;

        if (side == Side.RIGHT && blueY > split + h) side = Side.LEFT;
        else if (side == Side.LEFT && blueY < split - h) side = Side.RIGHT;
    }

    private void computeFieldAngle(double headingRad, double angVelRadPerSec) {
        double headingDeg = Math.toDegrees(headingRad);
        double leadDeg = Math.toDegrees(angVelRadPerSec) * TurretConstants.angleLeadTime;

        targetAngleDeg = AxonEncoder.wrap180(Alliance.mirrorHeadingDeg(fieldAngleDeg) - headingDeg - leadDeg);
    }

    public double getTargetAngleDeg() { return targetAngleDeg; }
    public double getTurretAngleDeg() { return AxonEncoder.wrap180(turretAngleDeg); }
    public double getTurretAngleContinuousDeg() { return turretAngleDeg; }
    public double getTurretVelDeg() { return turretVelDeg; }
    public double getErrorDeg() { return errorDeg; }
    public double getPower() { return power; }
    public double getDistanceToTarget() { return distanceToTarget; }
    public AxonEncoder getEncoder() { return encoder; }

    public boolean atTarget() {
        return Math.abs(errorDeg) <= InfiniteTurretConstants.toleranceDeg;
    }

    public void showTelemetry(Telemetry telemetry) {
        telemetry.addLine("=== INFINITE TURRET ===");
        telemetry.addData("mode", mode);
        telemetry.addData("target angle (deg)", "%.1f", targetAngleDeg);
        telemetry.addData("turret angle (deg)", "%.1f", getTurretAngleDeg());
        telemetry.addData("error (deg)", "%.1f", errorDeg);
        telemetry.addData("power", "%.3f", power);
        telemetry.addData("enc voltage", "%.3f", encoder.getVoltage());
        telemetry.addData("enc raw (deg)", "%.1f", encoder.getRawDeg());
        if (mode == Mode.FIELD_TARGET) {
            telemetry.addData("target side", autoSide ? side : "MANUAL");
            telemetry.addData("dist to target (in)", "%.1f", distanceToTarget);
        } else if (mode == Mode.FIELD_ANGLE) {
            telemetry.addData("field angle (deg)", "%.1f", fieldAngleDeg);
        }
    }
}
