package org.firstinspires.ftc.teamcode;

import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PIDFController;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Dolly Robot - Drive")
public class AutoDollyDriver extends LinearOpMode {

    private static final double TICKS_PER_REV     = 537.7;
    private static final double WHEEL_DIAMETER_MM = 96.0;
    private static final double GEAR_RATIO        = 1.0;

    private static final double WHEEL_CIRCUMFERENCE_M = (WHEEL_DIAMETER_MM / 1000.0) * Math.PI;
    private static final double TICKS_PER_METER = (TICKS_PER_REV * GEAR_RATIO) / WHEEL_CIRCUMFERENCE_M;

    private static final double MAX_SPEED_MPS   = 0.80;
    private static final double SLEW_RATE_PER_S = 0.60;
    private static final double STICK_DEADZONE  = 0.05;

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

        telemetry.addLine("Dolly Robot TeleOp Ready");
        telemetry.addLine("Can trai: Tien/Lui | Can phai: Xoay | Giu L1: 25%");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        imu.resetYaw();
        resetAllEncoders();
        leftVelPIDF.reset();
        rightVelPIDF.reset();
        headingPIDF.reset();

        double targetHeadingDeg = getYawDeg();
        double smoothedForward  = 0.0;
        double smoothedTurn     = 0.0;
        boolean wasTurning      = false;

        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = Math.min(loopTimer.seconds(), 0.1);
            loopTimer.reset();

            double rawForward = applyDeadzone(-gamepad1.left_stick_y, STICK_DEADZONE);
            double rawTurn    = applyDeadzone(gamepad1.right_stick_x, STICK_DEADZONE);

            double speedScale = gamepad1.left_bumper ? 0.25 : 0.50;
            double targetForward = rawForward * speedScale;
            double targetTurn    = rawTurn * speedScale;

            smoothedForward = approach(smoothedForward, targetForward, SLEW_RATE_PER_S * dt);
            smoothedTurn    = approach(smoothedTurn, targetTurn, SLEW_RATE_PER_S * dt);

            double yawDeg = getYawDeg();
            double turnCorrection = 0.0;

            boolean isTurning = Math.abs(rawTurn) > 0.0;
            if (isTurning) {
                targetHeadingDeg = yawDeg;
                headingPIDF.reset();
                wasTurning = true;
            } else {
                if (wasTurning) {
                    targetHeadingDeg = yawDeg;
                    headingPIDF.reset();
                    wasTurning = false;
                }
                if (Math.abs(smoothedForward) > 0.01) {
                    double headingError = AngleUnit.normalizeDegrees(targetHeadingDeg - yawDeg);
                    headingPIDF.setTargetPosition(0.0);
                    headingPIDF.updatePosition(-headingError);
                    turnCorrection = headingPIDF.run();
                }
            }

            if (Math.abs(smoothedForward) < 0.005 && Math.abs(smoothedTurn) < 0.005) {
                leftVelPIDF.reset();
                rightVelPIDF.reset();
                setSidePowers(0.0, 0.0);
            } else {
                double targetForwardVelMps = smoothedForward * MAX_SPEED_MPS;
                double leftVelMps  = getSideVelocityMps(leftFront, leftBack);
                double rightVelMps = getSideVelocityMps(rightFront, rightBack);

                leftVelPIDF.setTargetPosition(targetForwardVelMps);
                leftVelPIDF.updatePosition(leftVelMps);
                leftVelPIDF.updateFeedForwardInput(targetForwardVelMps);
                double baseLeftPower = leftVelPIDF.run();

                rightVelPIDF.setTargetPosition(targetForwardVelMps);
                rightVelPIDF.updatePosition(rightVelMps);
                rightVelPIDF.updateFeedForwardInput(targetForwardVelMps);
                double baseRightPower = rightVelPIDF.run();

                double totalTurn = smoothedTurn - turnCorrection;
                double leftPower  = Range.clip(baseLeftPower  + totalTurn, -speedScale, speedScale);
                double rightPower = Range.clip(baseRightPower - totalTurn, -speedScale, speedScale);

                setSidePowers(leftPower, rightPower);
            }

            telemetry.addData("Speed Mode", gamepad1.left_bumper ? "25% (Cham)" : "50% (Thuong)");
            telemetry.addData("Target Vel", "%.2f m/s", smoothedForward * MAX_SPEED_MPS);
            telemetry.addData("Actual Vel (L | R)", "%.2f | %.2f m/s",
                    getSideVelocityMps(leftFront, leftBack),
                    getSideVelocityMps(rightFront, rightBack));
            telemetry.addData("Distance", "%.2f m", getAverageDistanceM());
            telemetry.addData("Yaw / Target", "%.1f / %.1f deg", yawDeg, targetHeadingDeg);
            telemetry.update();
        }

        setSidePowers(0.0, 0.0);
    }

    private double applyDeadzone(double value, double deadzone) {
        return Math.abs(value) < deadzone ? 0.0 : value;
    }

    private double approach(double current, double target, double maxDelta) {
        double diff = target - current;
        if (Math.abs(diff) <= maxDelta) return target;
        return current + Math.signum(diff) * maxDelta;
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
