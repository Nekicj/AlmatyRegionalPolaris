package org.firstinspires.ftc.teamcode.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class InfiniteTurretConstants {

    public static double pwmMinUs = 500;
    public static double pwmMaxUs = 2500;

    public static boolean servoReversed = false;

    public static boolean encoderReversed = false;
    public static double encoderMinVoltage = 0.0;
    public static double encoderMaxVoltage = 3.3;
    public static double encoderOffsetDeg = 0;
    public static double voltageAtMinus180 = 3.051;
    public static double voltageAtPlus180 = 0.216;

    public static double servoDegPerTurretDeg = 0.79;

    public static double kP = 0.012;
    public static double kD = 0.0004;
    public static double kS = 0.04;
    public static double kV = 0.0;

    public static double maxPower = 1.0;
    public static double toleranceDeg = 1.0;
    public static double flipHysteresisDeg = 10;
}
