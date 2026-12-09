package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.robot.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.utils.PoseStorage;

public class TeleOpDriveSubsystem extends SubsystemBase {

    private final Follower follower;
    private final GoBildaPinpointDriver pinpoint;
    private final Telemetry telemetry;
    private final VoltageSensor voltageSensor;

    private boolean robotCentric = false;
    private double minVoltage = Double.MAX_VALUE;

    public TeleOpDriveSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this(hardwareMap, telemetry, Pose.zero());
    }

    public TeleOpDriveSubsystem(HardwareMap hardwareMap, Telemetry telemetry, Pose startPose) {
        this.telemetry = telemetry;
        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        follower.setPose(startPose);
        follower.update();
    }

    public void drive(double leftX, double leftY, double rightX) {
        double fieldForward = clip(leftY);
        double fieldLeft = clip(-leftX);
        double turn = clip(-rightX * RobotConstants.turnCoeff);

        double forward = fieldForward;
        double strafe = fieldLeft;

        if (!robotCentric) {
            double h = getHeading();
            double cos = Math.cos(h);
            double sin = Math.sin(h);
            forward = fieldForward * cos + fieldLeft * sin;
            strafe = -fieldForward * sin + fieldLeft * cos;
        }

        follower.manual(forward, strafe, turn);
    }

    public void setRobotCentric(boolean robotCentric) { this.robotCentric = robotCentric; }
    public boolean isRobotCentric() { return robotCentric; }

    public Follower getFollower() { return follower; }
    public Pose getPose() { return follower.pose(); }

    public double getX() { return follower.pose().x(); }
    public double getY() { return follower.pose().y(); }
    public double getHeading() { return follower.pose().heading(); }
    public double getAngularVelocity() { return follower.velocity().omega; }

    public void resetHeading() { follower.setHeading(0); }

    public void recalibrateImu() { pinpoint.recalibrateIMU(); }

    public void resetPinpoint() { pinpoint.resetPosAndIMU(); }

    public void setPose(Pose pose) { follower.setPose(pose); }

    private double clip(double v) {
        return Math.max(-1.0, Math.min(1.0, v));
    }

    @Override
    public void periodic() {
        follower.update();

        telemetry.addLine("=== DRIVE ===");
        telemetry.addData("x", "%.1f", getX());
        telemetry.addData("y", "%.1f", getY());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(getHeading()));
        telemetry.addData("centric", robotCentric ? "ROBOT" : "FIELD");
        if (PoseStorage.has()) {
            Pose saved = PoseStorage.get();
            telemetry.addData("saved auto pose", "x %.1f  y %.1f  h %.1f",
                    saved.x(), saved.y(), Math.toDegrees(saved.heading()));
        } else {
            telemetry.addData("saved auto pose", "none");
        }

        double voltage = voltageSensor.getVoltage();
        if (voltage > 1) minVoltage = Math.min(minVoltage, voltage);
        telemetry.addData("battery / min (V)", "%.2f / %.2f", voltage, minVoltage);
    }
}
