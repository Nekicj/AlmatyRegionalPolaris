package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.TurretConstants;
import org.firstinspires.ftc.teamcode.robot.controllers.TurretController;

import java.util.function.DoubleSupplier;

public class TurretSubsystem extends SubsystemBase {

    private final TurretController controller = new TurretController();
    private final Telemetry telemetry;

    private final DoubleSupplier robotX;
    private final DoubleSupplier robotY;
    private final DoubleSupplier robotHeading;
    private final DoubleSupplier robotAngVel;

    public TurretSubsystem(HardwareMap hardwareMap, Telemetry telemetry, String servoName,
                           DoubleSupplier robotX, DoubleSupplier robotY,
                           DoubleSupplier robotHeading, DoubleSupplier robotAngVel) {
        this.telemetry = telemetry;
        this.robotX = robotX;
        this.robotY = robotY;
        this.robotHeading = robotHeading;
        this.robotAngVel = robotAngVel;

        controller.initialize(hardwareMap, servoName);
    }

    private boolean enabled = true;

    public void setEnabled(boolean enabled) { this.enabled = enabled; }

    public void setMode(TurretController.Mode mode) { controller.setMode(mode); }

    public void setTargetPose(Pose newPose){
        controller.setAutoSide(false);
        TurretConstants.targetX = newPose.x();
        TurretConstants.targetY = newPose.y();
    }

    public void toggleMode() {
        controller.setMode(controller.getMode() == TurretController.Mode.FIELD_TARGET
                ? TurretController.Mode.FIELD_ANGLE
                : TurretController.Mode.FIELD_TARGET);
    }

    public void setFieldAngle(double deg) { controller.setFieldAngle(deg); }

    public double getDistanceToTarget() { return controller.getDistanceToTarget(); }
    public double getTargetAngleDeg() { return controller.getTargetAngleDeg(); }

    public void holdFieldAngle(double deg) {
        controller.setFieldAngle(deg);
        controller.setMode(TurretController.Mode.FIELD_ANGLE);
    }

    public void aimAtTarget() {
        controller.setMode(TurretController.Mode.FIELD_TARGET);
    }

    public void aimAtNearestSide() {
        controller.setAutoSide(true);
        controller.setMode(TurretController.Mode.FIELD_TARGET);
    }

    public void setAutoSide(boolean enabled) { controller.setAutoSide(enabled); }
    public TurretController.Mode getMode() { return controller.getMode(); }
    public TurretController.Side getSide() { return controller.getSide(); }

    @Override
    public void periodic() {
        if (!enabled) {
            controller.showTelemetry(telemetry);
            return;
        }
        controller.update(
                robotX.getAsDouble(),
                robotY.getAsDouble(),
                robotHeading.getAsDouble(),
                robotAngVel.getAsDouble()
        );
        controller.showTelemetry(telemetry);
    }
}