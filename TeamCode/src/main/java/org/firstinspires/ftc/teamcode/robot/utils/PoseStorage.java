package org.firstinspires.ftc.teamcode.robot.utils;

import com.pedropathing.math.Pose;

public final class PoseStorage {

    private static Pose pose = null;

    private PoseStorage() {}

    public static void save(Pose p) {
        if (p != null) pose = p;
    }

    public static boolean has() {
        return pose != null;
    }

    public static Pose get() {
        return pose;
    }
}
