package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.poseStorage;

@Autonomous(name="State Red Close")
@Configurable
public class StateRed extends OpMode{
    private Timer pathTimer;
    private Timer opModeTimer;
    public enum PathState{
        START_POSITION_SHOOT_POSITION,
        SHOOT_PRELOADS,
        SHOOT_POS_PREPARE_TOP,
        PREPARE_TOP_PICKUP_TOP,
        PICKUP_TOP_SHOOT_POS,
        SHOOT_TOP,
        SHOOT_POS_PREPARE_SECOND,
        PREPARE_SECOND_PICKUP_SECOND,
        PICKUP_SECOND_PREPARE_SECOND,
        PREPARE_SECOND_FINAL_SHOT_POS,
        SHOOT_SECOND,
        SHOOT_POS_END_POS,

    }
    PathState pathState;
    private final Pose startPose = new Pose(21.03797468354438,122.46835443037975,Math.toRadians(136)).mirror();
    private final Pose shootPose = new Pose(50.70422535211267,92.52899676540257,Math.toRadians(136)).mirror();
    private final Pose prepareTop = new Pose(42, 83.5,Math.toRadians(180)).mirror();
    private final Pose pickupTop = new Pose(16,83.5, Math.toRadians(180)).mirror();
    private final Pose prepareSecond = new Pose(59.31645569620253,59,Math.toRadians(180)).mirror();
    private final Pose pickupSecond = new Pose(8.886075949367092,59,Math.toRadians(180)).mirror();
    private final Pose finalShot = new Pose(50.70422535211267,92.52899676540257,Math.toRadians(145)).mirror();
    private final Pose endPose = new Pose(42.4, 35.46277665995975,Math.toRadians(180)).mirror();
    private boolean shootingStarted = false;
    //ROBOT
    Robot robot;
    //path slowing constraints

    private PathChain driveStartPosShootPos, driveShootPosPreparePos,
            drivePreparePosPickupPos, drivePickupPosShootPos,
            driveShootPosPrepareSecondPos, drivePrepareSecondPickupSecondPos,drivePickupSecondPrepareSecond,
            drivePrepareSecondPosFinalShotPos, driveShootPosEndPos;

    //path velocity constraints
    public void buildPaths(){
        //coordinates for starting pose > ending pose
        driveStartPosShootPos = robot.follower.pathBuilder()
                .addPath(new BezierLine(startPose,shootPose))
                .setLinearHeadingInterpolation(startPose.getHeading(),shootPose.getHeading(),0.9)
                .setGlobalDeceleration()
                .setBrakingStrength(1.2)
                .setBrakingStart(0.65)
                .build();
        driveShootPosPreparePos = robot.follower.pathBuilder()
                .addPath(new BezierLine(shootPose,prepareTop))
                .setLinearHeadingInterpolation(shootPose.getHeading(),prepareTop.getHeading(),0.6)
                .setGlobalDeceleration()
                .setBrakingStrength(1)
                .setBrakingStart(0.75)
                .build();
        drivePreparePosPickupPos = robot.follower.pathBuilder()
                .addPath(new BezierLine(prepareTop,pickupTop))
                .setLinearHeadingInterpolation(prepareTop.getHeading(),pickupTop.getHeading())
                .setVelocityConstraint(40)
                .build();
        drivePickupPosShootPos = robot.follower.pathBuilder()
                .addPath(new BezierLine(pickupTop,shootPose))
                .setLinearHeadingInterpolation(pickupTop.getHeading(),shootPose.getHeading())
                .setGlobalDeceleration()
                .setBrakingStrength(1.2)
                .setBrakingStart(0.75)
                .build();
        driveShootPosPrepareSecondPos = robot.follower.pathBuilder()
                .addPath(new BezierLine(shootPose,prepareSecond))
                .setLinearHeadingInterpolation(shootPose.getHeading(),prepareSecond.getHeading())
                .setGlobalDeceleration()
                .setBrakingStrength(1.2)
                .setBrakingStart(0.75)
                .build();
        drivePrepareSecondPickupSecondPos = robot.follower.pathBuilder()
                .addPath(new BezierLine(prepareSecond,pickupSecond))
                .setLinearHeadingInterpolation(prepareSecond.getHeading(),pickupSecond.getHeading())
                .setVelocityConstraint(40)
                .build();
        drivePickupSecondPrepareSecond = robot.follower.pathBuilder()
                .addPath(new BezierLine(pickupSecond,prepareSecond))
                .setLinearHeadingInterpolation(pickupSecond.getHeading(),prepareSecond.getHeading())
                .build();
        drivePrepareSecondPosFinalShotPos = robot.follower.pathBuilder()
                .addPath(new BezierLine(prepareSecond,finalShot))
                .setLinearHeadingInterpolation(prepareSecond.getHeading(),finalShot.getHeading())
                .setGlobalDeceleration()
                .setBrakingStrength(1.2)
                .setBrakingStart(0.75)
                .build();
        driveShootPosEndPos = robot.follower.pathBuilder()
                .addPath(new BezierLine(shootPose,endPose))
                .setLinearHeadingInterpolation(shootPose.getHeading(),endPose.getHeading())
                .build();
    }


    public void statePathUpdate(){
        switch(pathState){
            case START_POSITION_SHOOT_POSITION:
                robot.shooter.turnOn();
                if (!robot.follower.isBusy() && opModeTimer.getElapsedTimeSeconds()>2) {
                    setPathState(PathState.SHOOT_PRELOADS);
                }
                break;
            case SHOOT_PRELOADS:
                if (!robot.follower.isBusy() && pathTimer.getElapsedTimeSeconds()>1){
                    if (!shootingStarted) {
                        robot.autoShoot.startShootingSequence();
                        shootingStarted = true;
                    }
                    if(!robot.autoShoot.isRunning()){
                        shootingStarted = false;
                        robot.follower.followPath(driveShootPosPreparePos, true);
                        setPathState(PathState.SHOOT_POS_PREPARE_TOP);
                    }
                }
                break;
            case SHOOT_POS_PREPARE_TOP:
                if(!robot.follower.isBusy()){
                    robot.intake.setIntakePower(1);
                    robot.follower.followPath(drivePreparePosPickupPos,true);
                    setPathState(PathState.PREPARE_TOP_PICKUP_TOP);
                }
                break;
            case PREPARE_TOP_PICKUP_TOP:
                if(!robot.follower.isBusy()){
                    robot.intake.setIntakePower(0);
                    robot.follower.followPath(drivePickupPosShootPos,true);
                    setPathState(PathState.PICKUP_TOP_SHOOT_POS);
                }
                break;
            case PICKUP_TOP_SHOOT_POS:
                if (!robot.follower.isBusy()) {
                    setPathState(PathState.SHOOT_TOP);
                }
                break;
            case SHOOT_TOP:
                if (!robot.follower.isBusy() && pathTimer.getElapsedTimeSeconds() > 0.7) {
                    if (!shootingStarted) {
                        robot.autoShoot.startShootingSequence();
                        shootingStarted = true;
                    }
                    if(!robot.autoShoot.isRunning()){
                        shootingStarted = false;
                        robot.follower.followPath(driveShootPosPrepareSecondPos, true);
                        setPathState(PathState.SHOOT_POS_PREPARE_SECOND);
                    }
                }
                break;
            case SHOOT_POS_PREPARE_SECOND:
                if(!robot.follower.isBusy()){
                    robot.intake.setIntakePower(1);
                    robot.follower.followPath(drivePrepareSecondPickupSecondPos,true);
                    setPathState(PathState.PREPARE_SECOND_PICKUP_SECOND);
                }
                break;
            case PREPARE_SECOND_PICKUP_SECOND:
                if(!robot.follower.isBusy()){
                    robot.follower.followPath(drivePickupSecondPrepareSecond,true);
                    setPathState(PathState.PICKUP_SECOND_PREPARE_SECOND);
                    robot.intake.setIntakePower(0);
                }
                break;
            case PICKUP_SECOND_PREPARE_SECOND:
                if(!robot.follower.isBusy()){
                    robot.follower.followPath(drivePrepareSecondPosFinalShotPos,true);
                    setPathState(PathState.PREPARE_SECOND_FINAL_SHOT_POS);
                }
                break;
            case PREPARE_SECOND_FINAL_SHOT_POS:
                if (!robot.follower.isBusy()) {
                    robot.intake.setIntakePower(0);
                    setPathState(PathState.SHOOT_SECOND);
                }
                break;
            case SHOOT_SECOND:
                if (!robot.follower.isBusy() && pathTimer.getElapsedTimeSeconds() > 0.4) {
                    if (!shootingStarted) {
                        robot.autoShoot.startShootingSequence();
                        shootingStarted = true;
                    }
                    if(!robot.autoShoot.isRunning()){
                        shootingStarted = false;
                        robot.follower.followPath(driveShootPosEndPos, true);
                        setPathState(PathState.SHOOT_POS_END_POS);
                    }
                }
                break;

            case SHOOT_POS_END_POS:
                if (!robot.follower.isBusy() || opModeTimer.getElapsedTimeSeconds()>= 29.9){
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

    public void init(){
        robot = new Robot(hardwareMap, startPose, 135,144);
        pathTimer = new Timer();
        opModeTimer = new Timer();
        robot.shooter.setTargetRPM(2800);
        robot.hood.setCloseZone();
        buildPaths();
    }
    public void start(){
        opModeTimer.resetTimer();
        pathTimer.resetTimer();
        setPathState(PathState.START_POSITION_SHOOT_POSITION);
        robot.follower.followPath(driveStartPosShootPos, true);
    }
    public void loop(){
        statePathUpdate();
        robot.update();
        poseStorage.currentPose = robot.follower.getPose();

    }

}
