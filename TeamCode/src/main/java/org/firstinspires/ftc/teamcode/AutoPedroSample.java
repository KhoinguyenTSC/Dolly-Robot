package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Dolly Robot - Auto Pedro")
public class AutoPedroSample extends OpMode {

    private Follower follower;
    private PathChain missionPath;

    // He toa do Pedro Pathing: don vi INCH, goc RADIAN
    // Mui xe huong theo truc +X (heading = 0)
    private final Pose startPose = new Pose(0, 0, Math.toRadians(0));
    private final Pose midPose   = new Pose(48, 0, Math.toRadians(0));     // Di thang 48 inch (~1.22m)
    private final Pose endPose   = new Pose(72, 24, Math.toRadians(90));   // Re muot sang trai 90 do

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);

        // Luon dung setTangentHeadingInterpolation() cho xe banh thuong
        missionPath = follower.pathBuilder()
                // Doan 1: Di thang tu (0, 0) den (48, 0)
                .addPath(new BezierLine(startPose, midPose))
                .setTangentHeadingInterpolation()

                // Doan 2: Vong cong muot tu (48, 0) den (72, 24) qua diem uon (72, 0)
                .addPath(new BezierCurve(
                        midPose,
                        new Pose(72, 0),
                        endPose
                ))
                .setTangentHeadingInterpolation()
                .build();
    }

    @Override
    public void start() {
        follower.followPath(missionPath, true);
    }

    @Override
    public void loop() {
        follower.update();

        Pose pose = follower.getPose();
        telemetry.addData("Dang chay", follower.isBusy());
        telemetry.addData("X (inch)", "%.2f", pose.getX());
        telemetry.addData("Y (inch)", "%.2f", pose.getY());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.getHeading()));
        telemetry.update();
    }
}
