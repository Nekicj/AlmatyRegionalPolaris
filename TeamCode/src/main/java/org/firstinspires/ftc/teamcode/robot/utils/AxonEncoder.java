package org.firstinspires.ftc.teamcode.robot.utils;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class AxonEncoder {

    private final AnalogInput input;

    private boolean reversed = false;
    private double minVoltage = 0.0;
    private double maxVoltage = 3.3;

    private double voltage = 0;
    private double rawDeg = 0;
    private double lastRawDeg = 0;
    private double unwrappedDeg = 0;
    private boolean firstRead = true;

    public AxonEncoder(HardwareMap hardwareMap, String name) {
        input = hardwareMap.get(AnalogInput.class, name);
    }

    public void setReversed(boolean reversed) { this.reversed = reversed; }

    public void setVoltageRange(double minVoltage, double maxVoltage) {
        this.minVoltage = minVoltage;
        this.maxVoltage = maxVoltage;
    }

    public void update() {
        voltage = input.getVoltage();

        double span = maxVoltage - minVoltage;
        double t = span > 0 ? (voltage - minVoltage) / span : 0;
        t = Math.max(0, Math.min(1, t));

        double deg = t * 360.0;
        if (reversed) deg = 360.0 - deg;
        rawDeg = deg % 360.0;

        if (firstRead) {
            unwrappedDeg = rawDeg;
            firstRead = false;
        } else {
            unwrappedDeg += wrap180(rawDeg - lastRawDeg);
        }
        lastRawDeg = rawDeg;
    }

    public double getVoltage() { return voltage; }
    public double getRawDeg() { return rawDeg; }
    public double getUnwrappedDeg() { return unwrappedDeg; }

    public void setUnwrappedDeg(double deg) { unwrappedDeg = deg; }

    public void reset() { firstRead = true; }

    public static double wrap180(double deg) {
        deg %= 360.0;
        if (deg >= 180.0) deg -= 360.0;
        if (deg < -180.0) deg += 360.0;
        return deg;
    }
}
