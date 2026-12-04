package org.firstinspires.ftc.teamcode.constants;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.robot.utils.Alliance;

@Config
public class RobotConstants {
    public static double shooterSpeedBorder = 1200;
    public static double idleVelocity = 0;
    public static double intakeShootingMultiplier = 0.7;
    public static double intakePower       = -1;
    public static double outtakePower      = 1.0;
    public static double rollerPower       = -1.0;
    public static double shootIntakeCoeff  = 1;
    public static double stopperOpenTimeMs = 100;
    public static double turnCoeff         = 0.6;
    public static double activateStickThreshold = 0.2;
    public static double rumblePower       = 0.2;
    public static double rumbleReadyPower  = 1.0;

    public static double pinpointRecalibrateMs = 300;

    public static double alignKp          = 0.027;
    public static double alignMaxTurn     = 0.56;
    public static double alignDeadbandDeg = 0.4;
    public static double alignTurnSign    = -1.0;

    public enum AprilTagGroup {
        RED_RIGHT (new int[]{30, 31, 32, 33}),
        RED_LEFT  (new int[]{34, 35, 36, 37}),
        BLUE_LEFT(new int[]{38, 39, 40, 41}),
        BLUE_RIGHT (new int[]{42, 43, 44, 45});

        private final int[] ids;

        AprilTagGroup(int[] ids) { this.ids = ids; }

        public int[] getIds() { return ids; }

        public boolean contains(int id) {
            for (int tagId : ids) if (tagId == id) return true;
            return false;
        }

        public static AprilTagGroup own(boolean isRight) {
            return Alliance.get() == Alliance.RED
                    ? (isRight ? RED_RIGHT : RED_LEFT)
                    : (isRight ? BLUE_RIGHT : BLUE_LEFT);
        }

        public static AprilTagGroup[] ownAll() {
            return Alliance.get() == Alliance.RED
                    ? new AprilTagGroup[]{RED_RIGHT, RED_LEFT}
                    : new AprilTagGroup[]{BLUE_RIGHT, BLUE_LEFT};
        }
    }
}
