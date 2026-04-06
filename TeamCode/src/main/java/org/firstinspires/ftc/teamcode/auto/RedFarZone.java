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

@Autonomous(name="States Far Zone Red")
@Configurable
public class RedFarZone extends OpMode {
    private Timer pathTimer;
    private Timer opModeTimer;
    public enum PathState{
        SHOOT_PRELOADS,
        SHOOT_POS_PICKUP_FIRST,
        PICKUP_FIRST_BACK_POS,
        BACK_POS_PICKUP_SECOND,
        PICKUP_SECOND_SHOOT_POS,
        SHOOT_SECOND

    }
    PathState pathState;
    private final Pose shootPose = new Pose(57.9476861167002,9.851106639839015,Math.toRadians(110)).mirror();
    private final Pose pickupPose = new Pose(12.15, 10.14,Math.toRadians(180)).mirror();
    private final Pose backPose = new Pose(23.957746478873236,10.14, Math.toRadians(180)).mirror();
    private boolean shootingStarted = false;
    //ROBOT
    Robot robot;

    private PathChain driveShootPosPickupFirstPos, drivePickupFirstPosBackPos,
            driveBackPosPickupSecondPos, drivePickupPoseShootPos;

    //path velocity constraints
    public void buildPaths(){
        //coordinates for starting pose > ending pose
        driveShootPosPickupFirstPos = robot.follower.pathBuilder()
                .addPath(new BezierLine(shootPose,pickupPose))
                .setLinearHeadingInterpolation(shootPose.getHeading(),pickupPose.getHeading(),0.6)
                .setGlobalDeceleration()
                .setBrakingStrength(1.2)
                .setBrakingStart(0.65)
                .build();
        drivePickupFirstPosBackPos = robot.follower.pathBuilder()
                .addPath(new BezierLine(pickupPose,backPose))
                .setLinearHeadingInterpolation(pickupPose.getHeading(),backPose.getHeading())
                .setGlobalDeceleration()
                .setBrakingStrength(1)
                .setBrakingStart(0.75)
                .build();
        driveBackPosPickupSecondPos = robot.follower.pathBuilder()
                .addPath(new BezierLine(backPose,pickupPose))
                .setLinearHeadingInterpolation(backPose.getHeading(),pickupPose.getHeading())
                .setVelocityConstraint(40)
                .build();
        drivePickupPoseShootPos = robot.follower.pathBuilder()
                .addPath(new BezierLine(pickupPose,shootPose))
                .setLinearHeadingInterpolation(pickupPose.getHeading(),shootPose.getHeading(),0.8)
                .setGlobalDeceleration()
                .setBrakingStrength(1.2)
                .setBrakingStart(0.65)
                .build();
    }


    public void statePathUpdate(){
        switch(pathState){
            case SHOOT_PRELOADS:
                if (!shootingStarted) {
                    robot.autoShoot.startShootingSequence();
                    shootingStarted = true;
                }
                if(!robot.autoShoot.isRunning()){
                    shootingStarted = false;
                    robot.follower.followPath(driveShootPosPickupFirstPos, true);
                    setPathState(PathState.SHOOT_POS_PICKUP_FIRST);
                    robot.intake.setIntakePower(0.9);
                }
                break;
            case SHOOT_POS_PICKUP_FIRST:
                if(!robot.follower.isBusy()){
                    robot.follower.followPath(drivePickupPoseShootPos,true);
                    setPathState(PathState.PICKUP_SECOND_SHOOT_POS);
                }
                break;
            case PICKUP_SECOND_SHOOT_POS:
                if(!robot.follower.isBusy()){
                    setPathState(PathState.SHOOT_PRELOADS);
                }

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
        robot = new Robot(hardwareMap, shootPose, 8.8,144);
        pathTimer = new Timer();
        opModeTimer = new Timer();
        robot.hood.setFarZone();
        robot.init();
        robot.shooter.setTargetRPM(3600);
        buildPaths();
    }
    public void start(){
        opModeTimer.resetTimer();
        pathTimer.resetTimer();
        setPathState(PathState.SHOOT_PRELOADS);
    }
    public void loop(){
        if (opModeTimer.getElapsedTimeSeconds() < 30.0) {
            statePathUpdate();
            robot.update();
            poseStorage.currentPose = robot.follower.getPose();
        } else {
            // Stop all motors just in case
            robot.drivetrain.drive(0, 0, 0);
            robot.intake.setIntakePower(0);
            robot.shooter.turnOff();
            telemetry.addLine("OpMode ended: 30 seconds elapsed");
        }
    }

}
