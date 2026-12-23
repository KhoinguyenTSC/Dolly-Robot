package org.firstinspires.ftc.teamcode;

import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PIDFController;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Dolly Robot - Drive")
public class AutoDollyDriver extends LinearOpMode {

    private static final double TICKS_PER_REV     = 537.7;
    private static final double WHEEL_DIAMETER_MM = 96.0;
    private static final double GEAR_RATIO        = 1.0;

    private static final double WHEEL_CIRCUMFERENCE_M = (WHEEL_DIAMETER_MM / 1000.0) * Math.PI;
    private static final double TICKS_PER_METER = (TICKS_PER_REV * GEAR_RATIO) / WHEEL_CIRCUMFERENCE_M;

    private static final PIDFCoefficients VEL_PIDF_COEFFS = new PIDFCoefficients(
            0.35,
            0.0,
            0.02,
            0.65
    );

    private static final PIDFCoefficients HEADING_PIDF_COEFFS = new PIDFCoefficients(
            0.015,
            0.0,
            0.002,
            0.0
    );

    private double targetDistanceM = 5.5;
    private double totalTimeSec    = 15.0;
    private double rampTimeSec     = 2.0;

    private DcMotorEx leftFront, leftBack, rightFront, rightBack;
    private IMU imu;

    private PIDFController leftVelPIDF, rightVelPIDF, headingPIDF;

    @Override
    public void runOpMode() {
        leftFront  = hardwareMap.get(DcMotorEx.class, "left_front");
        leftBack   = hardwareMap.get(DcMotorEx.class, "left_back");
        rightFront = hardwareMap.get(DcMotorEx.class, "right_front");
        rightBack  = hardwareMap.get(DcMotorEx.class, "right_back");

        leftFront.setDirection(Constants.LEFT_FRONT_DIR);
        leftBack.setDirection(Constants.LEFT_BACK_DIR);
        rightFront.setDirection(Constants.RIGHT_FRONT_DIR);
        rightBack.setDirection(Constants.RIGHT_BACK_DIR);

        setAllZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        resetAllEncoders();

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters imuParams = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        );
        imu.initialize(imuParams);

        leftVelPIDF  = new PIDFController(VEL_PIDF_COEFFS);
        rightVelPIDF = new PIDFController(VEL_PIDF_COEFFS);
        headingPIDF  = new PIDFController(HEADING_PIDF_COEFFS);
        headingPIDF.setTargetPosition(0.0);

        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;
        while (opModeInInit()) {
            boolean up    = gamepad1.dpad_up;
            boolean down  = gamepad1.dpad_down;
            boolean left  = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;

            if (up && !prevUp)       targetDistanceM = Math.min(10.0, targetDistanceM + 0.5);
            if (down && !prevDown)   targetDistanceM = Math.max(1.0,  targetDistanceM - 0.5);
            if (right && !prevRight) totalTimeSec    = Math.min(30.0, totalTimeSec + 1.0);
            if (left && !prevLeft)   totalTimeSec    = Math.max(5.0,  totalTimeSec - 1.0);

            prevUp = up; prevDown = down; prevLeft = left; prevRight = right;

            double previewCruise = computeCruiseSpeed(targetDistanceM, totalTimeSec, rampTimeSec);
            telemetry.addLine("=== SAN SANG QUAY (Chinh bang D-pad) ===");
            telemetry.addData("Quang duong (Up/Down)", "%.1f m", targetDistanceM);
            telemetry.addData("Thoi gian (Left/Right)", "%.1f s", totalTimeSec);
            telemetry.addData("Toc do giu deu (Cruise)", "%.2f m/s", previewCruise);
            telemetry.addData("IMU Yaw", "%.1f deg", getYawDeg());
            telemetry.update();
        }

        if (isStopRequested()) return;

        imu.resetYaw();
        resetAllEncoders();
        leftVelPIDF.reset();
        rightVelPIDF.reset();
        headingPIDF.reset();
        headingPIDF.setTargetPosition(0.0);

        double cruiseVelMps = computeCruiseSpeed(targetDistanceM, totalTimeSec, rampTimeSec);
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive()) {
            double t = timer.seconds();
            if (t >= totalTimeSec) {
                break;
            }

            double targetVelMps = getSmoothProfileVelocity(t, totalTimeSec, rampTimeSec, cruiseVelMps);

            double leftVelMps  = getSideVelocityMps(leftFront, leftBack);
            double rightVelMps = getSideVelocityMps(rightFront, rightBack);

            leftVelPIDF.setTargetPosition(targetVelMps);
            leftVelPIDF.updatePosition(leftVelMps);
            leftVelPIDF.updateFeedForwardInput(targetVelMps);
            double baseLeftPower = leftVelPIDF.run();

            rightVelPIDF.setTargetPosition(targetVelMps);
            rightVelPIDF.updatePosition(rightVelMps);
            rightVelPIDF.updateFeedForwardInput(targetVelMps);
            double baseRightPower = rightVelPIDF.run();

            double yawDeg = getYawDeg();
            headingPIDF.updatePosition(yawDeg);
            double turnCorrection = headingPIDF.run();

            double leftPower  = Range.clip(baseLeftPower  - turnCorrection, -1.0, 1.0);
            double rightPower = Range.clip(baseRightPower + turnCorrection, -1.0, 1.0);

            setSidePowers(leftPower, rightPower);

            double traveledM = getAverageDistanceM();
            telemetry.addData("Thoi gian", "%.2f / %.1f s", t, totalTimeSec);
            telemetry.addData("Quang duong", "%.2f / %.1f m", traveledM, targetDistanceM);
            telemetry.addData("Target Vel", "%.2f m/s", targetVelMps);
            telemetry.addData("Actual Vel (L | R)", "%.2f | %.2f m/s", leftVelMps, rightVelMps);
            telemetry.addData("IMU Yaw", "%.2f deg", yawDeg);
            telemetry.update();
        }

        setSidePowers(0.0, 0.0);
    }

    private double computeCruiseSpeed(double distM, double totalT, double rampT) {
        double effectiveTime = Math.max(1.0, totalT - rampT);
        return distM / effectiveTime;
    }

    private double getSmoothProfileVelocity(double t, double totalT, double rampT, double vCruise) {
        double safeRamp = Math.min(rampT, totalT * 0.45);
        if (t < safeRamp) {
            return vCruise * 0.5 * (1.0 - Math.cos(Math.PI * t / safeRamp));
        } else if (t < totalT - safeRamp) {
            return vCruise;
        } else {
            double dt = t - (totalT - safeRamp);
            return vCruise * 0.5 * (1.0 + Math.cos(Math.PI * dt / safeRamp));
        }
    }

    private double getSideVelocityMps(DcMotorEx front, DcMotorEx back) {
        double avgTicksPerSec = (front.getVelocity() + back.getVelocity()) / 2.0;
        return avgTicksPerSec / TICKS_PER_METER;
    }

    private double getAverageDistanceM() {
        double sumTicks = leftFront.getCurrentPosition()
                + leftBack.getCurrentPosition()
                + rightFront.getCurrentPosition()
                + rightBack.getCurrentPosition();
        return (sumTicks / 4.0) / TICKS_PER_METER;
    }

    private double getYawDeg() {
        return AngleUnit.normalizeDegrees(
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES)
        );
    }

    private void setSidePowers(double left, double right) {
        leftFront.setPower(left);
        leftBack.setPower(left);
        rightFront.setPower(right);
        rightBack.setPower(right);
    }

    private void setAllZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        leftFront.setZeroPowerBehavior(behavior);
        leftBack.setZeroPowerBehavior(behavior);
        rightFront.setZeroPowerBehavior(behavior);
        rightBack.setZeroPowerBehavior(behavior);
    }

    private void resetAllEncoders() {
        DcMotorEx[] motors = {leftFront, leftBack, rightFront, rightBack};
        for (DcMotorEx m : motors) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }
}
