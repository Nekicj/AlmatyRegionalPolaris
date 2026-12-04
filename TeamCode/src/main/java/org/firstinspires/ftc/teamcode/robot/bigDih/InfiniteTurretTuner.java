package org.firstinspires.ftc.teamcode.robot.bigDih;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.InfiniteTurretConstants;
import org.firstinspires.ftc.teamcode.constants.TurretConstants;
import org.firstinspires.ftc.teamcode.robot.utils.AxonEncoder;

@TeleOp(name = "Infinite Turret Tuner", group = "tuning")
public class InfiniteTurretTuner extends OpMode {

    public static String servoName = "turret";
    public static String encoderName = "turretEncoder";

    public static double manualPower = 0.3;
    public static double turnsToMeasure = 1;

    public static double settleSec = 1.0;

    private enum State { MANUAL, MEASURING, GOTO_POS, HOLD_POS }
    private enum Point { MAX, MIN }

    private ServoImplEx servo;
    private AxonEncoder encoder;
    private Telemetry tele;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private State state = State.MANUAL;
    private double measureStartDeg = 0;
    private Point point = Point.MAX;
    private double holdPos = 0;

    private boolean hasMax = false, hasMin = false;
    private double maxUnwrapped = 0, minUnwrapped = 0;
    private double maxRawDeg = 0, minRawDeg = 0;
    private double lastUnwrapped = 0;
    private double encVel = 0;

    private double minVoltSeen = Double.MAX_VALUE;
    private double maxVoltSeen = -Double.MAX_VALUE;

    private String lastResult = "-";

    private boolean prevA, prevB, prevX, prevY, prevLeft, prevRight, prevDown;

    @Override
    public void init() {
        tele = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        servo = hardwareMap.get(ServoImplEx.class, servoName);
        setCrPwmRange();

        encoder = new AxonEncoder(hardwareMap, encoderName);
        applyEncoderSettings();
        encoder.update();
        lastUnwrapped = encoder.getUnwrappedDeg();
    }

    @Override
    public void start() {
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double dt = loopTimer.seconds();
        loopTimer.reset();

        applyEncoderSettings();
        encoder.update();
        double unwrapped = encoder.getUnwrappedDeg();
        encVel = dt > 0 ? (unwrapped - lastUnwrapped) / dt : 0;
        lastUnwrapped = unwrapped;

        double v = encoder.getVoltage();
        minVoltSeen = Math.min(minVoltSeen, v);
        maxVoltSeen = Math.max(maxVoltSeen, v);

        boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right, down = gamepad1.dpad_down;

        double power = 0;

        switch (state) {
            case MANUAL:
            case MEASURING:
                power = -gamepad1.left_stick_x * manualPower;
                setPower(power);

                if (a && !prevA) {
                    InfiniteTurretConstants.encoderOffsetDeg = encoder.getRawDeg();
                    encoder.setUnwrappedDeg(encoder.getRawDeg());
                    lastUnwrapped = encoder.getUnwrappedDeg();
                    lastResult = String.format("encoderOffsetDeg = %.2f", InfiniteTurretConstants.encoderOffsetDeg);
                }
                if (b && !prevB) {
                    minVoltSeen = Double.MAX_VALUE;
                    maxVoltSeen = -Double.MAX_VALUE;
                }
                if (x && !prevX && state == State.MANUAL) {
                    measureStartDeg = unwrapped;
                    state = State.MEASURING;
                }
                if (y && !prevY && state == State.MEASURING) {
                    double delta = unwrapped - measureStartDeg;
                    double turns = turnsToMeasure == 0 ? 1 : turnsToMeasure;
                    double ratio = Math.abs(delta) / (360.0 * turns);
                    InfiniteTurretConstants.servoDegPerTurretDeg = ratio;
                    lastResult = String.format("servoDegPerTurretDeg = %.4f  (enc delta %.1f deg)", ratio, delta);
                    state = State.MANUAL;
                }
                break;

            case GOTO_POS:
                servo.setPosition(holdPos);
                if (stateTimer.seconds() > settleSec) {
                    capture(unwrapped, v);
                    state = State.HOLD_POS;
                }
                break;

            case HOLD_POS:
                servo.setPosition(holdPos);
                break;
        }

        if (state == State.MANUAL || state == State.HOLD_POS) {
            if (right && !prevRight) goTo(Point.MAX);
            if (left && !prevLeft) goTo(Point.MIN);
        }

        if (down && !prevDown && state != State.MANUAL) {
            setCrPwmRange();
            setPower(0);
            state = State.MANUAL;
        }

        prevA = a; prevB = b; prevX = x; prevY = y; prevLeft = left; prevRight = right; prevDown = down;

        double ratio = InfiniteTurretConstants.servoDegPerTurretDeg == 0 ? 1 : InfiniteTurretConstants.servoDegPerTurretDeg;
        double turretDeg = (unwrapped - InfiniteTurretConstants.encoderOffsetDeg) / ratio;

        String direction = "spin with stick";
        if (Math.abs(power) > 0.05 && Math.abs(encVel) > 5) {
            direction = Math.signum(power) == Math.signum(encVel) ? "OK" : "flip servoReversed";
        }

        tele.addData("state", state);
        tele.addData("enc voltage", "%.3f", v);
        tele.addData("voltage min / max seen", "%.3f / %.3f", minVoltSeen, maxVoltSeen);
        tele.addData("enc raw (deg)", "%.2f", encoder.getRawDeg());
        tele.addData("enc unwrapped (deg)", "%.2f", unwrapped);
        tele.addData("enc vel (deg/s)", "%.1f", encVel);
        tele.addData("turret (deg)", "%.2f", turretDeg);
        tele.addData("turret wrapped (deg)", "%.2f", AxonEncoder.wrap180(turretDeg));
        if (state == State.MEASURING) {
            tele.addData("measured enc delta (deg)", "%.1f", unwrapped - measureStartDeg);
        }
        if (state == State.GOTO_POS || state == State.HOLD_POS) {
            tele.addData("holding", "%s  pos %.3f", point, holdPos);
        }
        tele.addData("V at max (+180)", "%.3f", InfiniteTurretConstants.voltageAtPlus180);
        tele.addData("V at min (-180)", "%.3f", InfiniteTurretConstants.voltageAtMinus180);
        tele.addData("power", "%.3f", power);
        tele.addData("direction", direction);
        tele.addData("result", lastResult);
        tele.addLine();
        tele.addLine("stick X: spin | A: zero | B: reset volt min/max");
        tele.addLine("X: start count | Y: stop count (turnsToMeasure)");
        tele.addLine("dpad right: go to max + save V | dpad left: go to min + save V");
        tele.addLine("dpad down: back to manual (servo mode only for dpad left/right)");
        tele.update();
    }

    private void goTo(Point p) {
        point = p;
        holdPos = p == Point.MAX ? TurretConstants.servoPosAtMaxAngle : TurretConstants.servoPosAtMinAngle;
        servo.setPwmRange(new PwmControl.PwmRange(TurretConstants.pwmMinUs, TurretConstants.pwmMaxUs));
        servo.setPosition(holdPos);
        stateTimer.reset();
        state = State.GOTO_POS;
    }

    private void capture(double unwrapped, double voltage) {
        if (point == Point.MAX) {
            InfiniteTurretConstants.voltageAtPlus180 = voltage;
            maxUnwrapped = unwrapped;
            maxRawDeg = encoder.getRawDeg();
            hasMax = true;
        } else {
            InfiniteTurretConstants.voltageAtMinus180 = voltage;
            minUnwrapped = unwrapped;
            minRawDeg = encoder.getRawDeg();
            hasMin = true;
        }
        lastResult = String.format("%s saved: V = %.3f", point, voltage);
        if (hasMax && hasMin) applyCalibration();
    }

    private void applyCalibration() {
        double delta = maxUnwrapped - minUnwrapped;
        boolean flip = delta < 0;
        boolean wrapCrossed = Math.abs((maxRawDeg - minRawDeg) - delta) > 180;

        double midRaw = ((minUnwrapped + maxUnwrapped) / 2.0) % 360.0;
        if (midRaw < 0) midRaw += 360.0;
        double offset = flip ? (360.0 - midRaw) % 360.0 : midRaw;

        InfiniteTurretConstants.servoDegPerTurretDeg = Math.abs(delta) / 360.0;
        InfiniteTurretConstants.encoderOffsetDeg = offset;
        if (flip) InfiniteTurretConstants.encoderReversed = !InfiniteTurretConstants.encoderReversed;

        applyEncoderSettings();
        encoder.reset();
        encoder.update();
        encoder.setUnwrappedDeg(offset + AxonEncoder.wrap180(encoder.getRawDeg() - offset));
        lastUnwrapped = encoder.getUnwrappedDeg();
        hasMax = false;
        hasMin = false;

        lastResult = String.format(
                "V(+180) = %.3f | V(-180) = %.3f | servoDegPerTurretDeg = %.4f | encoderOffsetDeg = %.2f | encoderReversed = %b%s",
                InfiniteTurretConstants.voltageAtPlus180, InfiniteTurretConstants.voltageAtMinus180,
                InfiniteTurretConstants.servoDegPerTurretDeg,
                offset,
                InfiniteTurretConstants.encoderReversed,
                wrapCrossed ? " | wrap crossed" : "");
    }

    @Override
    public void stop() {
        setPower(0);
    }

    private void setPower(double power) {
        if (InfiniteTurretConstants.servoReversed) power = -power;
        power = Math.max(-1, Math.min(1, power));
        servo.setPosition(0.5 + 0.5 * power);
    }

    private void setCrPwmRange() {
        servo.setPwmRange(new PwmControl.PwmRange(InfiniteTurretConstants.pwmMinUs, InfiniteTurretConstants.pwmMaxUs));
    }

    private void applyEncoderSettings() {
        encoder.setReversed(InfiniteTurretConstants.encoderReversed);
        encoder.setVoltageRange(InfiniteTurretConstants.encoderMinVoltage, InfiniteTurretConstants.encoderMaxVoltage);
    }
}
