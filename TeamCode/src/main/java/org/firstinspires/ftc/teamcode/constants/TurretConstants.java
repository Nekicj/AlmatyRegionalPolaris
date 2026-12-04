package org.firstinspires.ftc.teamcode.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class TurretConstants {

    public static double pwmMinUs = 500;
    public static double pwmMaxUs = 2500;

    public static double servoPosAtMinAngle = 0.953;
    public static double servoPosAtMaxAngle = 0.045;

    public static double maxAngleDeg = 180;

    public static double targetX = 35;
    public static double targetY = 35;

    public static double sideHysteresis = 4;

    public static double aimOffsetDeg = 0;

    public static double angleLeadTime = 0.08;

    public static double fieldAngleLeft = -90;
    public static double fieldAngleRight = 90;
}
