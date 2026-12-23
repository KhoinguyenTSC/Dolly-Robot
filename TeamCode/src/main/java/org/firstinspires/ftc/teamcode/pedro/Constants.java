package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.Encoder;
import com.pedropathing.ftc.localization.constants.DriveEncoderConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {

    // Chieu quay 4 motor (dung chung cho ca Auto va TeleOp)
    // Dao FORWARD <-> REVERSE neu banh quay nguoc khi chay thang
    public static final DcMotorSimple.Direction LEFT_FRONT_DIR  = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction LEFT_BACK_DIR   = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction RIGHT_FRONT_DIR = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction RIGHT_BACK_DIR  = DcMotorSimple.Direction.FORWARD;

    // 1. Thong so vat ly & PID (ban tu tune sau)
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(15.0); // Khoi luong thuc te ca robot + chan may + pin (kg)

    // 2. Rang buoc duong di (giam toc muot de khong rung chan may)
    public static PathConstraints pathConstraints = new PathConstraints(
            0.99,
            100.0,
            1.0,
            1.0
    );

    // 3. Cau hinh 4 motor banh xe
    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(0.45) // Gioi han cong suat 45% de an toan chan may, tang dan khi tune
            .leftFrontMotorName("left_front")
            .leftRearMotorName("left_back")
            .rightFrontMotorName("right_front")
            .rightRearMotorName("right_back")
            .leftFrontMotorDirection(LEFT_FRONT_DIR)
            .leftRearMotorDirection(LEFT_BACK_DIR)
            .rightFrontMotorDirection(RIGHT_FRONT_DIR)
            .rightRearMotorDirection(RIGHT_BACK_DIR);

    // 4. Cau hinh dinh vi bang 4 Encoder co san cua motor
    public static DriveEncoderConstants localizerConstants = new DriveEncoderConstants()
            .leftFrontMotorName("left_front")
            .leftRearMotorName("left_back")
            .rightFrontMotorName("right_front")
            .rightRearMotorName("right_back")
            // Dao FORWARD <-> REVERSE neu day xe toi ma X bi am
            .leftFrontEncoderDirection(Encoder.REVERSE)
            .leftRearEncoderDirection(Encoder.REVERSE)
            .rightFrontEncoderDirection(Encoder.FORWARD)
            .rightRearEncoderDirection(Encoder.FORWARD)
            // Do khoang cach thuc te giua tam cac banh xe (don vi: INCH, 1 inch = 25.4 mm)
            .robotLength(35.0) // Tam banh truoc <-> tam banh sau
            .robotWidth(38.0); // Tam banh trai <-> tam banh phai (chinh so nay khi tune goc quay)

    // 5. Khoi tao Follower
    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .driveEncoderLocalizer(localizerConstants)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .build();
    }
}
