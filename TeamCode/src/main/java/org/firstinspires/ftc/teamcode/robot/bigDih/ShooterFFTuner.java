package org.firstinspires.ftc.teamcode.robot.bigDih;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.robot.utils.Hubs;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "Shooter FF Tuner", group = "tuning")
public class ShooterFFTuner extends OpMode {
    private static final double START_POWER = 0.3;
    private static final double END_POWER = 0.9;
    private static final double POWER_STEP = 0.1;
    private static final double SETTLE_SEC = 2.5;
    private static final double SAMPLE_SEC = 0.8;

    private enum State { WAITING, SETTLE, SAMPLE, DONE }

    private DcMotorEx motor1;
    private DcMotorEx motor2;
    private VoltageSensor voltageSensor;
    private Telemetry tele;

    private final ElapsedTime timer = new ElapsedTime();
    private State state = State.WAITING;
    private double power = START_POWER;

    private double sumVel, sumVolts;
    private int samples;

    private final List<double[]> points = new ArrayList<>();
    private String result = "-";
    private boolean prevA, prevB;

    @Override
    public void init() {
        Hubs.enableBulkCaching(hardwareMap);
        tele = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        motor1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        motor2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        motor1.setDirection(DcMotorSimple.Direction.FORWARD);
        motor2.setDirection(DcMotorSimple.Direction.REVERSE);
        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        setPower(0);
    }

    @Override
    public void loop() {
        boolean a = gamepad1.a, b = gamepad1.b;

        if (a && !prevA && (state == State.WAITING || state == State.DONE)) {
            points.clear();
            result = "-";
            power = START_POWER;
            startStep();
        }
        if (b && !prevB) {
            state = State.WAITING;
        }
        prevA = a;
        prevB = b;

        double velocity = readVelocity();
        double battery = voltageSensor.getVoltage();

        switch (state) {
            case WAITING:
            case DONE:
                setPower(0);
                break;

            case SETTLE:
                setPower(power);
                if (timer.seconds() >= SETTLE_SEC) {
                    sumVel = 0;
                    sumVolts = 0;
                    samples = 0;
                    timer.reset();
                    state = State.SAMPLE;
                }
                break;

            case SAMPLE:
                setPower(power);
                sumVel += velocity;
                sumVolts += power * battery;
                samples++;
                if (timer.seconds() >= SAMPLE_SEC) {
                    points.add(new double[]{sumVel / samples, sumVolts / samples});
                    power += POWER_STEP;
                    if (power > END_POWER + 1e-6) {
                        finish();
                    } else {
                        startStep();
                    }
                }
                break;
        }

        boolean running = state == State.SETTLE || state == State.SAMPLE;
        tele.addData("state", state);
        tele.addData("power", "%.2f", running ? power : 0);
        tele.addData("velocity", velocity);
        tele.addData("battery", battery);
        for (int i = 0; i < points.size(); i++) {
            tele.addData("point " + (i + 1), "vel %.0f  volts %.2f", points.get(i)[0], points.get(i)[1]);
        }
        tele.addData("result", result);
        tele.addLine();
        tele.addLine("A: start | B: stop");
        tele.update();
    }

    private double readVelocity() {
        double v = Math.abs(motor1.getVelocity());
        if (ShooterConstants.averageEncoders) {
            v = (v + Math.abs(motor2.getVelocity())) / 2.0;
        }
        return v;
    }

    private void setPower(double p) {
        motor1.setPower(p);
        motor2.setPower(p);
    }

    private void startStep() {
        timer.reset();
        state = State.SETTLE;
    }

    private void finish() {
        state = State.DONE;
        int n = points.size();
        if (n < 2) {
            result = "not enough points";
            return;
        }

        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (double[] p : points) {
            sx += p[0];
            sy += p[1];
            sxx += p[0] * p[0];
            sxy += p[0] * p[1];
        }
        double denom = n * sxx - sx * sx;
        if (Math.abs(denom) < 1e-9) {
            result = "velocity did not change";
            return;
        }
        double kV = (n * sxy - sx * sy) / denom;
        double kS = (sy - kV * sx) / n;

        double meanY = sy / n, ssTot = 0, ssRes = 0;
        for (double[] p : points) {
            double fit = kS + kV * p[0];
            ssTot += (p[1] - meanY) * (p[1] - meanY);
            ssRes += (p[1] - fit) * (p[1] - fit);
        }
        double r2 = ssTot > 0 ? 1 - ssRes / ssTot : 0;

        ShooterConstants.kS = Math.max(0, kS);
        ShooterConstants.kV = kV;
        result = String.format("kS = %.3f  kV = %.6f  R2 = %.4f", ShooterConstants.kS, kV, r2);
    }

    @Override
    public void stop() {
        setPower(0);
    }
}
