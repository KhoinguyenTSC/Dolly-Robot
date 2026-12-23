package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Dolly Robot - TeleOp")
public class TeleOpDrive extends OpMode {

    private Follower follower;
    private DcMotorEx leftFront, leftBack, rightFront, rightBack;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(0, 0, 0));

        leftFront  = hardwareMap.get(DcMotorEx.class, "left_front");
        leftBack   = hardwareMap.get(DcMotorEx.class, "left_back");
        rightFront = hardwareMap.get(DcMotorEx.class, "right_front");
        rightBack  = hardwareMap.get(DcMotorEx.class, "right_back");

        leftFront.setDirection(Constants.LEFT_FRONT_DIR);
        leftBack.setDirection(Constants.LEFT_BACK_DIR);
        rightFront.setDirection(Constants.RIGHT_FRONT_DIR);
        rightBack.setDirection(Constants.RIGHT_BACK_DIR);

        // Phanh giu cung xe khi nha can de chan may khong bi troi
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void loop() {
        // Cap nhat toa do tu Pedro Localizer
        follower.update();

        // Lai kieu xe tang (Arcade): Can trai len/xuong = tien/lui, Can phai trai/phai = xoay
        double forward = -gamepad1.left_stick_y;
        double turn    =  gamepad1.right_stick_x;

        // Giu nut L1 (left_bumper) de di cham can vi tri chan may
        double speedScale = gamepad1.left_bumper ? 0.25 : 0.50;

        double leftPower  = (forward + turn) * speedScale;
        double rightPower = (forward - turn) * speedScale;

        double max = Math.max(1.0, Math.max(Math.abs(leftPower), Math.abs(rightPower)));
        leftFront.setPower(leftPower / max);
        leftBack.setPower(leftPower / max);
        rightFront.setPower(rightPower / max);
        rightBack.setPower(rightPower / max);

        Pose pose = follower.getPose();
        telemetry.addData("X (inch)", "%.2f", pose.getX());
        telemetry.addData("Y (inch)", "%.2f", pose.getY());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.getHeading()));
        telemetry.update();
    }
}
