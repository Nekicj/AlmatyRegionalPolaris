package org.firstinspires.ftc.teamcode.robot.utils;

import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants.ShotPoint;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

public final class ShotTable {

    private ShotTable() {}

    public static double velocity(double distance) {
        return interpolate(distance, true);
    }

    public static double hood(double distance) {
        double hood = interpolate(distance, false);
        return Math.max(ShooterConstants.hoodMin, Math.min(ShooterConstants.hoodMax, hood));
    }

    private static double interpolate(double distance, boolean velocity) {
        List<ShotPoint> pts = activePoints();
        if (pts.isEmpty()) {
            return velocity ? RobotConstants.shooterSpeedBorder : ShooterConstants.fixedHood;
        }

        ShotPoint first = pts.get(0);
        ShotPoint last = pts.get(pts.size() - 1);
        if (distance <= first.distance) return value(first, velocity);
        if (distance >= last.distance) return value(last, velocity);

        for (int i = 0; i < pts.size() - 1; i++) {
            ShotPoint a = pts.get(i);
            ShotPoint b = pts.get(i + 1);
            if (distance <= b.distance) {
                double span = b.distance - a.distance;
                double t = span > 0 ? (distance - a.distance) / span : 0;
                return value(a, velocity) + t * (value(b, velocity) - value(a, velocity));
            }
        }
        return value(last, velocity);
    }

    private static List<ShotPoint> activePoints() {
        List<ShotPoint> pts = new ArrayList<>();
        for (ShotPoint p : ShooterConstants.points()) {
            if (p != null && p.distance > 0) pts.add(p);
        }
        Collections.sort(pts, (a, b) -> Double.compare(a.distance, b.distance));
        return pts;
    }

    private static double value(ShotPoint p, boolean velocity) {
        return velocity ? p.velocity : p.hood;
    }
}
