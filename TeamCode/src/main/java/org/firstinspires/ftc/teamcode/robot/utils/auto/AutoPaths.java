package org.firstinspires.ftc.teamcode.robot.utils.auto;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import static com.pedropathing.api.Paths.*;

public final class AutoPaths {

    private AutoPaths() {}

    private static final double MIN_LENGTH = 0.5;

    private static boolean tooShort(Pose from, Pose to) {
        return Math.hypot(to.x() - from.x(), to.y() - from.y()) < MIN_LENGTH;
    }

    private static Path go(Pose from, Pose to) {
        if (tooShort(from, to)) return null;
        return line(from, to).linear(from, to);
    }

    private static Path via(Pose from, Pose mid, Pose to, boolean reversed) {
        double dir = Math.atan2(mid.y() - from.y(), mid.x() - from.x());
        double h = reversed ? dir + Math.PI : dir;

        boolean first = !tooShort(from, mid);
        boolean second = !tooShort(mid, to);

        if (!first && !second) return null;
        if (!first) return line(mid, to).linear(from.heading(), to.heading());

        Path a = line(from, mid).linear(h, h);
        if (!second) return a;
        return path(a, line(mid, to).linear(h, to.heading()));
    }

    public static Path startToScoreRight() {
        return go(FieldPositions.start(), FieldPositions.score_right());
    }

    public static Path scoreRightToHumanToTake() {
        return go(FieldPositions.score_right(), FieldPositions.human_to_take());
    }

    public static Path humanToTakeToHumanTake() {
        return go(FieldPositions.human_to_take(), FieldPositions.human_take());
    }

    public static Path scoreLeftToToFlowerLeft() {
        return go(FieldPositions.score_left(), FieldPositions.to_flower_left());
    }

    public static Path toFlowerLeftToFlowerLeft() {
        return go(FieldPositions.to_flower_left(), FieldPositions.flower_left());
    }

    public static Path flowerLeftToToFlowerLeft() {
        return go(FieldPositions.flower_left(), FieldPositions.to_flower_left());
    }

    public static Path toFlowerLeftToScoreLeft() {
        return go(FieldPositions.to_flower_left(), FieldPositions.score_left());
    }

    public static Path toFlowerBottomToFlowerBottom() {
        return go(FieldPositions.to_flower_bottom(), FieldPositions.flower_bottom());
    }

    public static Path flowerBottomToToFlowerBottom() {
        return go(FieldPositions.flower_bottom(), FieldPositions.to_flower_bottom());
    }

    public static Path toPark(Pose from) {
        return go(from, FieldPositions.park_pose());
    }

    public static Path scoreLeftToParkPose() {
        return go(FieldPositions.score_left(), FieldPositions.park_pose());
    }

    public static Path humanTakeToHumanDancing() {
        return go(FieldPositions.human_take(), FieldPositions.human_dancing());
    }

    public static Path humanDancingToScoreLeft() {
        return via(FieldPositions.human_dancing(), FieldPositions.human_to_flower_1(), FieldPositions.score_left(), true);
    }

    public static Path toFlowerBottomToScoreLeft() {
        return via(FieldPositions.to_flower_bottom(), FieldPositions.human_to_flower_1(), FieldPositions.score_left(), false);
    }

    public static Path scoreLeftToToFlowerBottom() {
        return via(FieldPositions.score_left(), FieldPositions.score_left_to_flower_bottom(), FieldPositions.to_flower_bottom(), false);
    }
}
