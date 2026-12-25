package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * Xe dolly quay phim.
 *
 * MANUAL (dat xe vao vi tri): can trai = tien/lui, can phai = xoay, giu L1 = cham.
 * TAKE (tu dong):
 *   A = quay tien, Y = quay lui, B = dung em
 *   D-pad len/xuong = chinh quang duong (5.0 - 6.0 m), giu nguyen cho 5 take
 */
@TeleOp(name = "Dolly Robot - Drive")
public class DollyDriver extends OpMode {

    private static final double TICKS_PER_REV     = 537.7;
    private static final double WHEEL_DIAMETER_MM = 96.0;
    private static final double GEAR_RATIO        = 1.0;
    // Do thuc te: neu xe chay 5.10 m khi dat 5.00 m thi nhan voi 5.00/5.10
    private static final double TICKS_PER_METER =
            (TICKS_PER_REV * GEAR_RATIO) / (WHEEL_DIAMETER_MM / 1000.0 * Math.PI);

    private static final double MIN_DISTANCE_M = 5.0;
    private static final double MAX_DISTANCE_M = 6.0;
    private static final double DISTANCE_STEP_M = 0.25;
    private static final double COUNTDOWN_S = 2.0; // cho gimbal va xe dung yen

    private static final double MANUAL_SLEW_PER_S = 0.60;
    private static final double STICK_DEADZONE    = 0.05;

    // static: giu nguyen khi chay lai OpMode (mat khi tat app)
    private static double distanceM = MIN_DISTANCE_M;

    private enum State { MANUAL, COUNTDOWN, TAKE }

    private final DcMotorEx[] motors = new DcMotorEx[4]; // LF, LB, RF, RB
    private final int[] startTicks = new int[4];
    private List<LynxModule> hubs;
    private IMU imu;
    private VoltageSensor battery;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();

    private State state = State.MANUAL;
    private TakeController take;
    private double takeDirection;
    private double voltage;
    private double manualForward, manualTurn, manualHeading;
    private int takeCount;
    private String lastResult = "-";

    @Override
    public void init() {
        String[] names = {"left_front", "left_back", "right_front", "right_back"};
        DcMotorSimple.Direction[] directions = {
                Constants.LEFT_FRONT_DIR, Constants.LEFT_BACK_DIR,
                Constants.RIGHT_FRONT_DIR, Constants.RIGHT_BACK_DIR
        };
        for (int i = 0; i < 4; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, names[i]);
            motors[i].setDirection(directions[i]);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motors[i].setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));

        battery = hardwareMap.voltageSensor.iterator().next();
        voltage = battery.getVoltage();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("San sang. A = take tien, Y = take lui, B = dung");
        telemetry.addData("Quang duong", "%.2f m / %.1f s",
                distanceM, TakeController.durationS(distanceM));
        telemetry.addData("Pin", "%.1f V", battery.getVoltage());
    }

    @Override
    public void start() {
        imu.resetYaw();
        manualHeading = 0.0;
        // Bo qua nut da bam truoc khi Start (vd. Start+A de ket noi gamepad)
        gamepad1.aWasPressed();
        gamepad1.yWasPressed();
        gamepad1.bWasPressed();
        loopTimer.reset();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();

        if (voltageTimer.seconds() > 0.2) {
            voltage += 0.3 * (battery.getVoltage() - voltage);
            voltageTimer.reset();
        }

        double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        double yawRate = imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;

        // Doc het 3 nut moi vong de khong con lenh cu bi giu lai
        boolean forwardPressed = gamepad1.aWasPressed();
        boolean backPressed = gamepad1.yWasPressed();
        boolean stopPressed = gamepad1.bWasPressed();
        boolean longer = gamepad1.dpadUpWasPressed();
        boolean shorter = gamepad1.dpadDownWasPressed();

        switch (state) {
            case MANUAL:
                if (longer)  distanceM = Math.min(MAX_DISTANCE_M, distanceM + DISTANCE_STEP_M);
                if (shorter) distanceM = Math.max(MIN_DISTANCE_M, distanceM - DISTANCE_STEP_M);
                if (forwardPressed || backPressed) {
                    takeDirection = forwardPressed ? 1.0 : -1.0;
                    stopMotors();
                    stateTimer.reset();
                    state = State.COUNTDOWN;
                } else {
                    driveManual(dt, yaw, yawRate);
                }
                break;

            case COUNTDOWN:
                if (stopPressed) {
                    returnToManual(yaw, "Da huy");
                } else if (stateTimer.seconds() >= COUNTDOWN_S) {
                    for (int i = 0; i < 4; i++) startTicks[i] = motors[i].getCurrentPosition();
                    // Huong luc bat dau la huong phai giu trong ca take
                    take = new TakeController(distanceM, takeDirection, yaw);
                    takeCount++;
                    stateTimer.reset();
                    state = State.TAKE;
                }
                break;

            case TAKE:
                double t = stateTimer.seconds();
                if (stopPressed) take.requestStop(t);

                double[] pos = new double[4];
                double[] vel = new double[4];
                for (int i = 0; i < 4; i++) {
                    pos[i] = (motors[i].getCurrentPosition() - startTicks[i]) / TICKS_PER_METER;
                    vel[i] = motors[i].getVelocity() / TICKS_PER_METER;
                }
                double[] power = take.update(t, pos, vel, yaw, yawRate, voltage);
                for (int i = 0; i < 4; i++) motors[i].setPower(power[i]);

                double distance = (pos[0] + pos[1] + pos[2] + pos[3]) / 4.0;
                telemetry.addData("Muc tieu / Thuc", "%.2f / %.2f m", take.getTargetPos(), distance);
                telemetry.addData("Van toc dat", "%.2f m/s", take.getTargetVel());
                telemetry.addData("Lech huong", "%.1f deg",
                        TakeController.wrapDeg(yaw - take.getHeadingTarget()));

                if (take.isDone()) {
                    String result = take.getFault() != null
                            ? "LOI: " + take.getFault()
                            : String.format("%.2f m, %.1f s, lech %.1f deg", distance, t,
                            TakeController.wrapDeg(yaw - take.getHeadingTarget()));
                    returnToManual(yaw, result);
                }
                break;
        }

        telemetry.addData("Trang thai", state);
        telemetry.addData("Take so", takeCount);
        telemetry.addData("Ket qua truoc", lastResult);
        telemetry.addData("Quang duong", "%.2f m / %.1f s",
                distanceM, TakeController.durationS(distanceM));
        telemetry.addData("Pin", "%.1f V", voltage);
    }

    @Override
    public void stop() {
        stopMotors();
    }

    private void driveManual(double dt, double yaw, double yawRate) {
        double scale = gamepad1.left_bumper ? 0.25 : 0.50;
        double stickForward = applyDeadzone(-gamepad1.left_stick_y);
        double stickTurn = applyDeadzone(gamepad1.right_stick_x);

        double step = MANUAL_SLEW_PER_S * dt;
        manualForward += Range.clip(stickForward * scale - manualForward, -step, step);
        manualTurn += Range.clip(stickTurn * scale - manualTurn, -step, step);

        double correction = 0.0;
        if (stickTurn != 0.0 || Math.abs(manualTurn) > 0.01) {
            manualHeading = yaw;
        } else if (Math.abs(manualForward) > 0.01) {
            correction = Range.clip(
                    TakeController.HEADING_KP * TakeController.wrapDeg(manualHeading - yaw)
                            - TakeController.HEADING_KD * yawRate,
                    -TakeController.MAX_TURN, TakeController.MAX_TURN);
        }

        double turn = manualTurn - correction; // duong = quay phai
        double left = Range.clip(manualForward + turn, -scale, scale);
        double right = Range.clip(manualForward - turn, -scale, scale);
        motors[0].setPower(left);
        motors[1].setPower(left);
        motors[2].setPower(right);
        motors[3].setPower(right);
    }

    private void returnToManual(double yaw, String result) {
        stopMotors();
        lastResult = result;
        manualForward = 0.0;
        manualTurn = 0.0;
        manualHeading = yaw;
        state = State.MANUAL;
    }

    private void stopMotors() {
        for (DcMotorEx motor : motors) motor.setPower(0.0);
    }

    private static double applyDeadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : value;
    }
}
