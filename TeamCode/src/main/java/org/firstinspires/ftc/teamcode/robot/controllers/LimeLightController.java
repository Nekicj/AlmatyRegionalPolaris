package org.firstinspires.ftc.teamcode.robot.controllers;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.constants.RobotConstants.AprilTagGroup;

import java.util.ArrayList;
import java.util.List;

public class LimeLightController {

    public static class TagTarget {
        public final int id;
        public final double tx;
        public final double ty;
        public final double ta;

        public TagTarget(int id, double tx, double ty, double ta) {
            this.id = id; this.tx = tx; this.ty = ty; this.ta = ta;
        }
    }

    private final Limelight3A limelight;
    private final List<TagTarget> targets = new ArrayList<>();

    public LimeLightController(HardwareMap hardwareMap, String limelightName) {
        limelight = hardwareMap.get(Limelight3A.class, limelightName);
        limelight.setPollRateHz(100);
        limelight.start();
    }

    public void setPipeline(int index) { limelight.pipelineSwitch(index); }

    public void update() {
        targets.clear();

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return;

        double frameArea = result.getTa();
        for (FiducialResult f : result.getFiducialResults()) {
            targets.add(new TagTarget(
                    f.getFiducialId(),
                    f.getTargetXDegrees(),
                    f.getTargetYDegrees(),
                    frameArea
            ));
        }
    }

    public List<TagTarget> getTargets() { return targets; }

    public List<Integer> getVisibleIds() {
        List<Integer> ids = new ArrayList<>();
        for (TagTarget t : targets) ids.add(t.id);
        return ids;
    }

    public boolean seesAnything() { return !targets.isEmpty(); }

    public boolean isConnected() { return limelight.isConnected(); }

    public TagTarget getBestTarget(AprilTagGroup... candidates) {
        TagTarget best = null;
        for (TagTarget t : targets) {
            boolean mine = false;
            for (AprilTagGroup g : candidates) {
                if (g.contains(t.id)) { mine = true; break; }
            }
            if (!mine) continue;
            if (best == null || t.ta > best.ta) best = t;
        }
        return best;
    }

    public boolean sees(AprilTagGroup group) {
        return getBestTarget(group) != null;
    }

    public AprilTagGroup detect(AprilTagGroup... candidates) {
        for (AprilTagGroup group : candidates) {
            if (sees(group)) return group;
        }
        return null;
    }
}