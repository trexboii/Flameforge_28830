package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.paths.Path;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.teleOp.Farmingdale;

@Autonomous(name="Score Preloads Red")
@Configurable
public class ScorePreloadsRed extends OpMode {
    private Follower follower;
    private Timer pathTimer;
    private Timer opModeTimer;
    private Timer shotTimer;
    private DcMotor shooter = null;
    private Servo kicker = null;
    private ElapsedTime axonTime = new ElapsedTime();
    public static double axonStart = 0.1;
    public static double axonEnd = 0.35;
    private enum AxonState { IDLE,MOVING_TO_END, WAITING_TO_RETURN}
    private AxonState axonState = AxonState.IDLE;
    private DcMotor intake = null;
    private int ballsRemaining = 3;
    //listed in seconds
    static private double DELAY_BETWEEN_SHOTS=3;


    public enum PathState{
        START_POSITION_SHOOT_POSITION,
        SHOOT_PRELOAD,
        SHOOT_POS_END_POS
    }
    PathState  pathState;
    private final Pose startPose = new Pose(123.2897384305835,122.1307847082495,Math.toRadians(45));
    private final Pose shootPose = new Pose(94.01207243460763,92.13078470824951 ,Math.toRadians(45));
    private final Pose endPose = new Pose(100, 75,Math.toRadians(0));

    private PathChain driveStartPosShootPos, driveShootPosEndPos;


    public void buildPaths(){
        //coordinates for starting pose > ending pose
        driveStartPosShootPos = follower.pathBuilder()
                .addPath(new BezierLine(startPose,shootPose))
                .setLinearHeadingInterpolation(startPose.getHeading(),shootPose.getHeading(),0.9)
                .build();
        driveShootPosEndPos = follower.pathBuilder()
                .addPath(new BezierLine(shootPose,endPose))
                .setLinearHeadingInterpolation(shootPose.getHeading(),endPose.getHeading())
                .build();
    }


    public void statePathUpdate(){
        switch(pathState){
            case START_POSITION_SHOOT_POSITION:
                if (!follower.isBusy()) {
                    follower.followPath(driveStartPosShootPos, true);
                    setPathState(PathState.SHOOT_PRELOAD);
                }
                break;
            case SHOOT_PRELOAD:
                //might want to eventually start the flywheel spinning
                //then add timer before kicking
                if (pathTimer.getElapsedTimeSeconds() < 0.1) {
                    shooter.setPower(0.9);
                }
                if (!follower.isBusy()){
                    //shoot with kicker thingy
                    if (ballsRemaining > 0) {
                        if (axonState == AxonState.IDLE) {
                            if (shotTimer.getElapsedTimeSeconds() > DELAY_BETWEEN_SHOTS) {
                                intake.setPower(0);
                                shotTimer.resetTimer();
                                axonTime.reset();
                                axonState = AxonState.MOVING_TO_END;
                            } else {
                                intake.setPower(0.9);
                            }
                        } else {
                            intake.setPower(0);
                        }
                    }
                    else {
                        follower.followPath(driveShootPosEndPos, true);
                        setPathState(PathState.SHOOT_POS_END_POS);
                    }
                }
                break;
            case SHOOT_POS_END_POS:
                if (!follower.isBusy()){
                    pathTimer.resetTimer();
                    if (pathTimer.getElapsedTimeSeconds() > 2) {
                        shooter.setPower(0);
                        intake.setPower(0);
                    }
                    telemetry.addLine("Done all paths");
                }
                break;
            default:
                telemetry.addLine("No State Commanded");
                break;
        }
    }

    public void setPathState(PathState newState){
        pathState = newState;
        pathTimer.resetTimer();
    }
    private void updateAxon() {
        switch (axonState) {
            case IDLE:
                // do nothing
                break;

            case MOVING_TO_END:
                kicker.setPosition(axonEnd);
                if (axonTime.seconds() > 0.25) { // kick duration
                    axonTime.reset();
                    axonState = AxonState.WAITING_TO_RETURN;
                }
                break;

            case WAITING_TO_RETURN:
                kicker.setPosition(axonStart);
                if (axonTime.seconds() > 0.25) {
                    axonState = AxonState.IDLE;
                    ballsRemaining -= 1;
                }
                break;
        }
    }


    @Override
    public void init(){
        pathState = PathState.START_POSITION_SHOOT_POSITION;
        pathTimer = new Timer();
        opModeTimer = new Timer();
        shotTimer = new Timer();
        follower = Constants.createFollower(hardwareMap);
        //add in mechanical stuff like kicker
        follower.setPose(startPose);
        intake = hardwareMap.get(DcMotor.class,"intake");
        intake.setDirection(DcMotor.Direction.REVERSE);
        kicker = hardwareMap.get(Servo.class,"kicker");
        shooter = hardwareMap.get(DcMotorEx.class,"shooter");
        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        buildPaths();
        kicker.setPosition(axonStart);
    }
    public void start(){
        opModeTimer.resetTimer();
        shotTimer.resetTimer();
        pathTimer.resetTimer();
        setPathState(pathState);
    }
    public void loop(){
        updateAxon();
        follower.update();
        statePathUpdate();

        telemetry.addData("path state", pathState.toString());
        telemetry.addData("x",follower.getPose().getX());
        telemetry.addData("y",follower.getPose().getY());
        telemetry.addData("heading",follower.getPose().getHeading());
        telemetry.addData("path time",pathTimer.getElapsedTimeSeconds());
    }
}
