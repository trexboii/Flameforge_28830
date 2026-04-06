package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "Move From Close Zone Red")
@Configurable
public class MoveFromCloseRed extends OpMode {

    private Follower follower;
    private PathChain drivePath;
    private boolean startedPath = false;

    // ---- POSES ----
    private final Pose startPose =
            new Pose(122.84909456740444, 119.95171026156942, Math.toRadians(90));

    private final Pose endPose =
            new Pose(95.03420523138833, 122, Math.toRadians(90));

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(startPose);

        drivePath = follower.pathBuilder()
                .addPath(new BezierLine(startPose, endPose))
                .setLinearHeadingInterpolation(
                        startPose.getHeading(),
                        endPose.getHeading()
                )
                .build();
    }

    @Override
    public void start() {
        follower.followPath(drivePath, true);
        startedPath = true;
    }

    @Override
    public void loop() {
        follower.update();

        telemetry.addData("Following Path", startedPath && follower.isBusy());
        telemetry.addData("X", follower.getPose().getX());
        telemetry.addData("Y", follower.getPose().getY());
        telemetry.addData("Heading", follower.getPose().getHeading());
        telemetry.update();
    }
}
