package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.TurretConstants;
import org.firstinspires.ftc.teamcode.robot.controllers.InfiniteTurretController;

import java.util.function.DoubleSupplier;

public class InfiniteTurretSubsystem extends SubsystemBase {

    private final InfiniteTurretController controller = new InfiniteTurretController();
    private final Telemetry telemetry;

    private final DoubleSupplier robotX;
    private final DoubleSupplier robotY;
    private final DoubleSupplier robotHeading;
    private final DoubleSupplier robotAngVel;

    public InfiniteTurretSubsystem(HardwareMap hardwareMap, Telemetry telemetry,
                                   String servoName, String encoderName,
                                   DoubleSupplier robotX, DoubleSupplier robotY,
                                   DoubleSupplier robotHeading, DoubleSupplier robotAngVel) {
        this.telemetry = telemetry;
        this.robotX = robotX;
        this.robotY = robotY;
        this.robotHeading = robotHeading;
        this.robotAngVel = robotAngVel;

        controller.initialize(hardwareMap, servoName, encoderName);
    }

    public void setMode(InfiniteTurretController.Mode mode) { controller.setMode(mode); }
    public InfiniteTurretController.Mode getMode() { return controller.getMode(); }

    public void setTargetPose(Pose newPose) {
        controller.setAutoSide(false);
        TurretConstants.targetX = newPose.x();
        TurretConstants.targetY = newPose.y();
    }

    public void toggleMode() {
        controller.setMode(controller.getMode() == InfiniteTurretController.Mode.FIELD_TARGET
                ? InfiniteTurretController.Mode.FIELD_ANGLE
                : InfiniteTurretController.Mode.FIELD_TARGET);
    }

    public void setFieldAngle(double deg) { controller.setFieldAngle(deg); }

    public void holdFieldAngle(double deg) {
        controller.setFieldAngle(deg);
        controller.setMode(InfiniteTurretController.Mode.FIELD_ANGLE);
    }

    public void holdRobotAngle(double deg) {
        controller.setRobotAngle(deg);
        controller.setMode(InfiniteTurretController.Mode.ROBOT_ANGLE);
    }

    public void aimAtTarget() {
        controller.setMode(InfiniteTurretController.Mode.FIELD_TARGET);
    }

    public void aimAtNearestSide() {
        controller.setAutoSide(true);
        controller.setMode(InfiniteTurretController.Mode.FIELD_TARGET);
    }

    public void setAutoSide(boolean enabled) { controller.setAutoSide(enabled); }
    public InfiniteTurretController.Side getSide() { return controller.getSide(); }

    public void rezero() { controller.rezero(); }
    public void setEnabled(boolean enabled) { controller.setEnabled(enabled); }

    public double getDistanceToTarget() { return controller.getDistanceToTarget(); }
    public double getTargetAngleDeg() { return controller.getTargetAngleDeg(); }
    public double getTurretAngleDeg() { return controller.getTurretAngleDeg(); }
    public boolean atTarget() { return controller.atTarget(); }

    @Override
    public void periodic() {
        controller.update(
                robotX.getAsDouble(),
                robotY.getAsDouble(),
                robotHeading.getAsDouble(),
                robotAngVel.getAsDouble()
        );
        controller.showTelemetry(telemetry);
    }
}
