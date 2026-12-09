package org.firstinspires.ftc.teamcode.robot.utils.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.utils.Alliance;
import org.opencv.core.Mat;

public class FieldPositions {

    private static final PoseFactory p = PoseFactory.radians();

    private static final Pose START = p.of(40.2, -8.5, Math.toRadians(90));
    private static final Pose SCORE_RIGHT = p.of(40.2, -8.5, Math.toRadians(90));
    private static final Pose SCORE_LEFT = p.of(44.5, 111.9, Math.toRadians(270));

    private static final Pose FLOWER_BOTTOM = p.of(-4,        32,Math.toRadians(180));
    private static final Pose TO_FLOWER_BOTTOM = p.of(6,        31.8,Math.toRadians(180));
    private static final Pose FLOWER_LEFT = p.of(32.2,        113.5,Math.toRadians(90));
    private static final Pose TO_FLOWER_LEFT = p.of(32.2,        102.6,Math.toRadians(90));

    private static final Pose HUMAN_TO_TAKE = p.of(-7.2,5,Math.toRadians(270));
    private static final Pose HUMAN_TAKE = p.of(-7,-8,Math.toRadians(270));
    private static final Pose HUMAN_DO_TAKE = p.of(-9,-7,4.7);
    private static final Pose HUMAN_DANCING = p.of(0,0,Math.toRadians(270));

    private static final Pose HUMAN_TO_FLOWER_1 = p.of(14.3,77.3,Math.toRadians(77));
    private static final Pose SCORE_LEFT_TO_FLOWER_BOTTOM = p.of(14.3,77.3,Math.toRadians(77));;
    private static final Pose PARK_RED  = p.of( -6, 99, 0);

    private static final Pose SCAN = p.of(20,20,0);

    private static final Pose LEFT_BOTTOM = p.of(14,41.630,6.28);
    private static final Pose RIGHT_BOTTOM = p.of(14,-29.61,6.28);

    private static final Pose RIGHT_HIVE = p.of(44.0,37.1,0);
    private static final Pose LEFT_HIVE = p.of(44.0,74,0);

    private static final Pose RESET_POSE = p.of(-8.4,-6.0,0);
    private static final Pose PARK = p.of(-5,81.2,Math.toRadians(9));

    public static Pose scan(){return SCAN;}
    public static Pose score_left(){return SCORE_LEFT;}
    public static Pose flower_left(){return FLOWER_LEFT;}
    public static Pose start() { return START; }
    public static Pose score_right() { return SCORE_RIGHT; }
    public static Pose park()  { return PARK_RED; }
    public static Pose flower_bottom() {return FLOWER_BOTTOM;}
    public static Pose human_to_take(){return HUMAN_TO_TAKE;}
    public static Pose human_do_take(){return HUMAN_DO_TAKE;}
    public static Pose human_take(){return HUMAN_TAKE;}
    public static Pose human_dancing(){return HUMAN_DANCING;}
    public static Pose left_bottom(){return LEFT_BOTTOM;}
    public static Pose right_bottom(){return RIGHT_BOTTOM;}
    public static Pose right_hive(){return RIGHT_HIVE;}
    public static Pose left_hive(){return LEFT_HIVE;}
    public static Pose reset_pose(){return RESET_POSE;}
    public static Pose to_flower_left(){return TO_FLOWER_LEFT;}
    public static Pose to_flower_bottom(){return TO_FLOWER_BOTTOM;}
    public static Pose human_to_flower_1(){return HUMAN_TO_FLOWER_1;}
    public static Pose score_left_to_flower_bottom(){return SCORE_LEFT_TO_FLOWER_BOTTOM;}
    public static Pose park_pose(){return PARK;}

    private static Pose mirror(Pose bluePose) {
        double headingDeg = Math.toDegrees(bluePose.heading());
        return p.of(
            Alliance.mirrorX(bluePose.x()),
            Alliance.mirrorY(bluePose.y()),
            Alliance.mirrorHeadingDeg(headingDeg)
        );
    }
}
