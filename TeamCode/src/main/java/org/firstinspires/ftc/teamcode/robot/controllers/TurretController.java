/**
 * @author David Tolegenov - 27674 Kiroshi
 */

package org.firstinspires.ftc.teamcode.robot.controllers;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.TurretConstants;
import org.firstinspires.ftc.teamcode.robot.utils.Alliance;
import org.firstinspires.ftc.teamcode.robot.utils.auto.FieldPositions;

public class TurretController {

    public enum Mode { FIELD_TARGET, FIELD_ANGLE }
    public enum Side { LEFT, RIGHT }

    private ServoImplEx servo;

    private Mode mode = Mode.FIELD_TARGET;
    private double fieldAngleDeg = 0;

    private boolean autoSide = false;
    private Side side = Side.RIGHT;

    private double targetAngleDeg = 0;
    private double distanceToTarget = 0;

    public void initialize(HardwareMap hardwareMap, String servoName) {
        servo = hardwareMap.get(ServoImplEx.class, servoName);
        servo.setPwmRange(new PwmControl.PwmRange(TurretConstants.pwmMinUs, TurretConstants.pwmMaxUs));
    }

    public void setMode(Mode mode) { this.mode = mode; }
    public Mode getMode() { return mode; }

    public void setFieldAngle(double deg) { fieldAngleDeg = deg; }

    public void setAutoSide(boolean enabled) { autoSide = enabled; }
    public boolean isAutoSide() { return autoSide; }
    public Side getSide() { return side; }

    public void update(double robotX, double robotY, double headingRad, double angVelRadPerSec) {
        double trackAngleDeg = computeFieldTarget(robotX, robotY, headingRad);
        switch (mode) {
            case FIELD_TARGET: targetAngleDeg = trackAngleDeg; break;
            case FIELD_ANGLE:  computeFieldAngle(headingRad, angVelRadPerSec); break;
        }
        servo.setPosition(angleToServoPos(targetAngleDeg));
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
        return normalizeDeg(Math.toDegrees(absoluteAngle - headingRad) + TurretConstants.aimOffsetDeg);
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

        targetAngleDeg = normalizeDeg(Alliance.mirrorHeadingDeg(fieldAngleDeg) - headingDeg - leadDeg );
    }

    public double getTargetAngleDeg() { return targetAngleDeg; }
    public double getDistanceToTarget() { return distanceToTarget; }

    private double angleToServoPos(double angleDeg) {
        double max = TurretConstants.maxAngleDeg;
        double clamped = Math.max(-max, Math.min(max, angleDeg));
        double t = (clamped + max) / (2.0 * max);
        return TurretConstants.servoPosAtMinAngle
                + t * (TurretConstants.servoPosAtMaxAngle - TurretConstants.servoPosAtMinAngle);
    }

    private double normalizeDeg(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg < -180.0) deg += 360.0;
        return deg;
    }

    public void showTelemetry(Telemetry telemetry) {
        telemetry.addLine("=== TURRET ===");
        telemetry.addData("mode", mode);
        telemetry.addData("target angle (deg)", "%.1f", targetAngleDeg);
        telemetry.addData("servo pos", "%.4f", servo.getPosition());
        telemetry.addData("target side", autoSide ? side : "MANUAL");
        telemetry.addData("dist to target (in)", "%.1f", distanceToTarget);
        if (mode == Mode.FIELD_ANGLE) {
            telemetry.addData("field angle (deg)", "%.1f", fieldAngleDeg);
        }
    }
}