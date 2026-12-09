package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.utils.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.pedro.Constants;

public class DriveSubsystem extends SubsystemBase {

    private final Follower follower;
    private final Telemetry telemetry;

    private String pathName = "-";
    private Pose pathStart = null;
    private Pose pathEnd = null;
    private int pathCount = 0;

    public DriveSubsystem(HardwareMap hardwareMap, Pose startPose,Telemetry telemetry) {
        this.telemetry = telemetry;
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
    }

    public Follower getFollower() {
        return follower;
    }

    public Pose getPose() {
        return follower.pose();
    }

    public void followPath(Path path) {
        followPath(path, "path");
    }

    public void followPath(Path path, String name) {
        pathName = name;
        pathStart = follower.pose();
        pathEnd = path.endPose();
        pathCount++;
        follower.follow(path);
    }

    public String getPathName() { return pathName; }

    public void markSkipped(String name) {
        pathName = name + " (skipped, zero length)";
        pathStart = follower.pose();
        pathEnd = null;
        pathCount++;
    }

    public int getPathCount() { return pathCount; }

    public int getPathIndex() {
        return follower.following() ? follower.pathIndex() : -1;
    }

    public void hold(Pose pose) {
        follower.hold(pose);
    }

    public boolean isBusy() {
        return follower.isBusy();
    }

    public double getX(){
        return follower.pose().x();
    }

    public double getY(){
        return follower.pose().y();
    }

    public double getHeading(){
        return follower.pose().heading();
    }

    public double getAngularVelocity(){
        return follower.velocity().omega;
    }

    @Override
    public void periodic() {
        follower.update();
        PoseStorage.save(follower.pose());
        showPathTelemetry();
    }

    public void stop() {
        follower.stop();
    }

    private void showPathTelemetry() {
        Pose pose = follower.pose();

        telemetry.addLine("=== PATH ===");
        telemetry.addData("path", "#%d %s", pathCount, pathName);
        telemetry.addData("mode", follower.mode());
        if (follower.following()) {
            telemetry.addData("segment", follower.pathIndex());
            telemetry.addData("completion", "%.0f%%", follower.completion() * 100);
            telemetry.addData("remaining (in)", "%.1f", follower.remainingDistance());
        }
        if (pathStart != null) {
            telemetry.addData("from", formatPose(pathStart));
        }
        if (pathEnd != null) {
            telemetry.addData("to", formatPose(pathEnd));
            telemetry.addData("dist to end (in)", "%.1f", pose.distance(pathEnd));
        }
        telemetry.addData("robot", formatPose(pose));
    }

    private static String formatPose(Pose p) {
        return String.format("x %.1f  y %.1f  h %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    public void debug(){
        telemetry.addLine("DriveSubsystem");
        telemetry.addData("x",follower.pose().x());
        telemetry.addData("y",follower.pose().y());
        telemetry.addData("heading",follower.pose().heading());
        telemetry.update();
    }
}