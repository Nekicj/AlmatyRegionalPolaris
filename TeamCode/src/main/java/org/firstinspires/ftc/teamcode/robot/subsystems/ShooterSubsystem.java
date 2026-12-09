package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.robot.controllers.ShooterController;
import org.firstinspires.ftc.teamcode.robot.utils.ShotTable;

import java.util.function.DoubleSupplier;

public class ShooterSubsystem extends SubsystemBase {

    private final ShooterController shooterController;
    private final Telemetry telemetry;
    private final DoubleSupplier distance;

    private boolean spinning = false;
    private boolean tuneMode = false;
    private boolean enabled = true;

    public ShooterSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this(hardwareMap, telemetry, null);
    }

    public ShooterSubsystem(HardwareMap hardwareMap, Telemetry telemetry, DoubleSupplier distance) {
        this.telemetry = telemetry;
        this.distance = distance;
        shooterController = new ShooterController();
        shooterController.initialize(hardwareMap, "shooter1", "shooter2");
    }

    public void setSpinning(boolean spinning) { this.spinning = spinning; }
    public boolean isSpinning() { return spinning; }

    public void setTuneMode(boolean tuneMode) { this.tuneMode = tuneMode; }

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
        if (!enabled) spinning = false;
    }
    public boolean isTuneMode() { return tuneMode; }

    public void setTargetVelocity(double velocity) {
        shooterController.setShooterVelocity(velocity);
    }

    public double getDistance() {
        return distance != null ? distance.getAsDouble() : 0;
    }

    private boolean distanceActive() {
        return ShooterConstants.useDistance && distance != null;
    }

    public double getShotVelocity() {
        if (tuneMode) return ShooterConstants.tuneVelocity;
        if (distanceActive()) return ShotTable.velocity(getDistance());
        return RobotConstants.shooterSpeedBorder;
    }

    public double getShotHood() {
        if (tuneMode) return ShooterConstants.tuneHood;
        if (distanceActive()) return ShotTable.hood(getDistance());
        return ShooterConstants.fixedHood;
    }

    public double getTargetVelocity() {
        return spinning ? getShotVelocity() : 0;
    }

    public boolean isReady() {
        return isReady(ShooterConstants.readyTolerance);
    }

    public boolean isReady(double tolerance) {
        return spinning && shooterController.isReadyToShoot(tolerance);
    }

    @Override
    public void periodic() {
        if (!enabled) {
            shooterController.setOpenLoopPower(0);
        } else if (spinning) {
            shooterController.setShooterVelocity(getShotVelocity());
        } else {
            shooterController.setOpenLoopPower(ShooterConstants.idlePower);
        }
        shooterController.setHoodPosition(getShotHood());
        shooterController.update();

        if (distance != null) {
            telemetry.addData("Shot distance", "%.1f", getDistance());
        }
        telemetry.addData("Shot mode", tuneMode ? "TUNE" : distanceActive() ? "DISTANCE" : "FIXED");
        telemetry.addData("Shot velocity / hood", "%.0f / %.3f", getShotVelocity(), getShotHood());
        shooterController.showTelemetry(telemetry);
    }
}
