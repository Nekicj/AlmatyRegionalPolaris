package org.firstinspires.ftc.teamcode.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ShooterConstants {

    public static class ShotPoint {
        public double distance;
        public double velocity;
        public double hood;

        public ShotPoint(double distance, double velocity, double hood) {
            this.distance = distance;
            this.velocity = velocity;
            this.hood = hood;
        }
    }

    public static boolean useDistance = true;

    public static ShotPoint p1 = new ShotPoint(40, 970, 0.185);

    public static double fixedHood = 0.185;

    public static double tuneVelocity = 1850;
    public static double tuneHood = 0.185;
    public static double tuneVelocityStep = 25;
    public static double tuneHoodStep = 0.01;

    public static double hoodMin = 0.0;
    public static double hoodMax = 1.0;

    public static double readyTolerance = 70;
    public static double teleopRumbleTolerance = 50;
    public static double idlePower = 0.5;

    public static double kS = 1.971;
    public static double kV = 0.004487;
    public static double kPUp = 0.03;
    public static double kPDown = 0.01;
    public static double kI = 0;
    public static double iZone = 60;
    public static double iMaxVolts = 1.0;

    public static double velocityFilter = 0.4;
    public static boolean averageEncoders = false;
    public static double voltageReadPeriodMs = 150;

    public static ShotPoint[] points() {
        return new ShotPoint[]{p1};
    }
}
