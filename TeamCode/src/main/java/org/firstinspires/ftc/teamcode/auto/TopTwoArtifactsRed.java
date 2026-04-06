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
import org.firstinspires.ftc.teamcode.teleOp.StatesRed;

@Autonomous(name="Top Two Artifacts Red")
@Configurable
public class TopTwoArtifactsRed extends OpMode {
    private Follower follower;
    private Timer pathTimer;
    private Timer opModeTimer;
    private Timer shotTimer;
    private DcMotorEx shooter,shooter2 = null;
    private Servo kicker = null;
    private DcMotorEx turret = null;
    private ElapsedTime axonTime = new ElapsedTime();
    public static double axonStart = 0.5;
    public static double axonEnd = 0.75;
    private enum AxonState { IDLE,MOVING_TO_END, WAITING_TO_RETURN}
    private AxonState axonState = AxonState.IDLE;
    private DcMotor intake = null;
    private int ballsRemaining = 3;
    //listed in seconds
    static private double DELAY_BETWEEN_SHOTS=1.3;
    static private double KICK_TIME = 0.25;

    private final ElapsedTime PIDTimer = new ElapsedTime();
    private final ElapsedTime ShooterPIDTimer = new ElapsedTime();
    public static double kPs = 0.0001;
    public static double kDs = 0;
    public static double kFs = 0.00021;
    public double lastErrorRPM = 0;
    public static double targetRPM = 3000;
    double currentRPM=0;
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
    PathState  pathState;
    private final Pose startPose = new Pose(21.03797468354438,122.46835443037975,Math.toRadians(136)).mirror();
    private final Pose shootPose = new Pose(50.70422535211267,92.52899676540257,Math.toRadians(136)).mirror();
    private final Pose prepareTop = new Pose(42, 83.5,Math.toRadians(180)).mirror();
    private final Pose pickupTop = new Pose(16,83.5, Math.toRadians(180)).mirror();
    private final Pose prepareSecond = new Pose(59.31645569620253,59,Math.toRadians(180)).mirror();
    private final Pose pickupSecond = new Pose(8.886075949367092,59,Math.toRadians(180)).mirror();
    private final Pose finalShot = new Pose(50.70422535211267,92.52899676540257,Math.toRadians(145)).mirror();
    private final Pose endPose = new Pose(42.4, 35.46277665995975,Math.toRadians(180)).mirror();

    //path slowing constraints

    private PathChain driveStartPosShootPos, driveShootPosPreparePos,
            drivePreparePosPickupPos, drivePickupPosShootPos,
            driveShootPosPrepareSecondPos, drivePrepareSecondPickupSecondPos,drivePickupSecondPrepareSecond,
            drivePrepareSecondPosFinalShotPos, driveShootPosEndPos;

    //path velocity constraints

    public void buildPaths(){
        //coordinates for starting pose > ending pose
        driveStartPosShootPos = follower.pathBuilder()
                .addPath(new BezierLine(startPose,shootPose))
                .setLinearHeadingInterpolation(startPose.getHeading(),shootPose.getHeading(),0.9)
                .setGlobalDeceleration()
                .setBrakingStrength(1.2)
                .setBrakingStart(0.65)
                .build();
        driveShootPosPreparePos = follower.pathBuilder()
                .addPath(new BezierLine(shootPose,prepareTop))
                .setLinearHeadingInterpolation(shootPose.getHeading(),prepareTop.getHeading(),0.6)
                .setGlobalDeceleration()
                .setBrakingStrength(1)
                .setBrakingStart(0.75)
                .build();
        drivePreparePosPickupPos = follower.pathBuilder()
                .addPath(new BezierLine(prepareTop,pickupTop))
                .setLinearHeadingInterpolation(prepareTop.getHeading(),pickupTop.getHeading())
                .setVelocityConstraint(25)
                .build();
        drivePickupPosShootPos = follower.pathBuilder()
                .addPath(new BezierLine(pickupTop,shootPose))
                .setLinearHeadingInterpolation(pickupTop.getHeading(),shootPose.getHeading())
                .setGlobalDeceleration()
                .setBrakingStrength(1.2)
                .setBrakingStart(0.65)
                .build();
        driveShootPosPrepareSecondPos = follower.pathBuilder()
                .addPath(new BezierLine(shootPose,prepareSecond))
                .setLinearHeadingInterpolation(shootPose.getHeading(),prepareSecond.getHeading())
                .setGlobalDeceleration()
                .setBrakingStrength(1.2)
                .setBrakingStart(0.65)
                .build();
        drivePrepareSecondPickupSecondPos = follower.pathBuilder()
                .addPath(new BezierLine(prepareSecond,pickupSecond))
                .setLinearHeadingInterpolation(prepareSecond.getHeading(),pickupSecond.getHeading())
                .setVelocityConstraint(25)
                .build();
        drivePickupSecondPrepareSecond = follower.pathBuilder()
                .addPath(new BezierLine(pickupSecond,prepareSecond))
                .setLinearHeadingInterpolation(pickupSecond.getHeading(),prepareSecond.getHeading())
                .build();
        drivePrepareSecondPosFinalShotPos = follower.pathBuilder()
                .addPath(new BezierLine(prepareSecond,finalShot))
                .setLinearHeadingInterpolation(prepareSecond.getHeading(),finalShot.getHeading())
                .setGlobalDeceleration()
                .setBrakingStrength(1.2)
                .setBrakingStart(0.65)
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
                    setPathState(PathState.SHOOT_PRELOADS);
                }
                break;
            case SHOOT_PRELOADS:
                //might want to eventually start the flywheel spinning
                //then add timer before kicking
                if (!follower.isBusy() && pathTimer.getElapsedTimeSeconds()>1){
                    runShootingSequence(driveShootPosPreparePos,PathState.SHOOT_POS_PREPARE_TOP);
                }
                break;
            case SHOOT_POS_PREPARE_TOP:
                if(!follower.isBusy()){
                    intake.setPower(1);
                    follower.followPath(drivePreparePosPickupPos,true);
                    setPathState(PathState.PREPARE_TOP_PICKUP_TOP);
                }
                break;
            case PREPARE_TOP_PICKUP_TOP:
                if(!follower.isBusy()){
                    follower.followPath(drivePickupPosShootPos,true);
                    ballsRemaining=3;
                    setPathState(PathState.PICKUP_TOP_SHOOT_POS);
                }
                break;
            case PICKUP_TOP_SHOOT_POS:
                if (!follower.isBusy()) {
                    intake.setPower(0);
                    setPathState(PathState.SHOOT_TOP);
                }
                break;
            case SHOOT_TOP:
                if (!follower.isBusy() && pathTimer.getElapsedTimeSeconds() > 0.4) {
                    runShootingSequence(driveShootPosPrepareSecondPos, PathState.SHOOT_POS_PREPARE_SECOND);
                }
                break;
            case SHOOT_POS_PREPARE_SECOND:
                if(!follower.isBusy()){
                    intake.setPower(1);
                    follower.followPath(drivePrepareSecondPickupSecondPos,true);
                    setPathState(PathState.PREPARE_SECOND_PICKUP_SECOND);
                }
                break;
            case PREPARE_SECOND_PICKUP_SECOND:
                if(!follower.isBusy()){
                    follower.followPath(drivePickupSecondPrepareSecond,true);
                    ballsRemaining=3;
                    setPathState(PathState.PICKUP_SECOND_PREPARE_SECOND);
                    intake.setPower(0.5);
                }
                break;
            case PICKUP_SECOND_PREPARE_SECOND:
                if(!follower.isBusy()){
                    follower.followPath(drivePrepareSecondPosFinalShotPos,true);
                    ballsRemaining=3;
                    setPathState(PathState.PREPARE_SECOND_FINAL_SHOT_POS);
                    intake.setPower(0.5);
                }
                break;
            case PREPARE_SECOND_FINAL_SHOT_POS:
                if (!follower.isBusy()) {
                    intake.setPower(0);
                    setPathState(PathState.SHOOT_SECOND);
                }
                break;
            case SHOOT_SECOND:
                if (!follower.isBusy() && pathTimer.getElapsedTimeSeconds() > 0.4) {
                    runShootingSequence(driveShootPosEndPos, PathState.SHOOT_POS_END_POS);
                }
                break;

            case SHOOT_POS_END_POS:
                if (!follower.isBusy() || opModeTimer.getElapsedTimeSeconds()>= 29.9){
                    intake.setPower(0);
                    shooter.setPower(0);
                    shooter2.setPower(0);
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
                break;

            case MOVING_TO_END:
                kicker.setPosition(axonEnd); // kick
                if (axonTime.seconds() > KICK_TIME) {
                    axonTime.reset();
                    axonState = AxonState.WAITING_TO_RETURN;
                }
                break;

            case WAITING_TO_RETURN:
                kicker.setPosition(axonStart); // return kicker// still off
                if (axonTime.seconds() > KICK_TIME) {
                    axonTime.reset();
                    axonState = AxonState.IDLE;
                    ballsRemaining--;          // decrement ball count after full cycle
                    shotTimer.resetTimer();    // start delay for next shot
                }
                break;
        }
    }

    private void runShootingSequence(PathChain nextPath, PathState nextState) {

        // If we still have balls to shoot
        if (ballsRemaining > 0) {

            // Stage ball while waiting
            intake.setPower(0.5);

            // Fire every 0.7 seconds (if kicker is idle)
            if (axonState == AxonState.IDLE &&
                    shotTimer.getElapsedTimeSeconds() > 1) {

                intake.setPower(0);   // stop intake before kick
                axonTime.reset();
                axonState = AxonState.MOVING_TO_END;
            }

        } else {

            // Done shooting
            intake.setPower(0);
            shooter.setPower(0);
            shooter2.setPower(0);

            follower.followPath(nextPath, true);
            setPathState(nextState);
        }
    }




    private void setShooterSpeed(double targetRPM){
        double ticksPerRev = 28;
        currentRPM = (shooter.getVelocity() / ticksPerRev) * 60.0;
        double Serror = targetRPM - currentRPM;
        if (ShooterPIDTimer.seconds()>0.01) {


            double Sd = (Serror - lastErrorRPM) / ShooterPIDTimer.seconds();
            double shooterpower = kPs * Serror + kDs * Sd + kFs*targetRPM;
            shooterpower = Math.max(-1.0, Math.min(1.0, shooterpower));
            shooter.setPower(shooterpower);
            shooter2.setPower(shooterpower);
            lastErrorRPM = Serror;
            ShooterPIDTimer.reset();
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
        shooter2 = hardwareMap.get(DcMotorEx.class,"shooter2");
        turret = hardwareMap.get(DcMotorEx.class,"turret");
        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        buildPaths();
        kicker.setPosition(axonStart);
    }
    public void start(){
        opModeTimer.resetTimer();
        shotTimer.resetTimer();
        pathTimer.resetTimer();
        setPathState(pathState);
        ShooterPIDTimer.reset();
        turret.setPower(0);
    }
    public void loop(){
        updateAxon();
        follower.update();
        statePathUpdate();
        StatesRed.startPose = follower.getPose();
        setShooterSpeed(targetRPM);


        telemetry.addData("path state", pathState.toString());
        telemetry.addData("x",follower.getPose().getX());
        telemetry.addData("y",follower.getPose().getY());
        telemetry.addData("heading",follower.getPose().getHeading());
        telemetry.addData("RPM",currentRPM);
        telemetry.addData("path time",pathTimer.getElapsedTimeSeconds());
    }
}
