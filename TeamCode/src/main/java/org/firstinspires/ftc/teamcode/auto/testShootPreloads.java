package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name="Shoot Preloads Short")
@Configurable
public class testShootPreloads extends OpMode {

    private Follower follower;
    private Timer pathTimer;
    private Timer shotTimer;
    private Timer opModeTimer;

    private DcMotorEx shooter;
    private DcMotor intake;
    private Servo kicker;

    private ElapsedTime axonTime = new ElapsedTime();

    public static double axonStart = 0.1;
    public static double axonEnd = 0.3;
    public static double DELAY_BETWEEN_SHOTS = 1;

    private int ballsRemaining = 3;

    private enum AxonState { IDLE, MOVING_TO_END, WAITING_TO_RETURN }
    private AxonState axonState = AxonState.IDLE;

    private enum AutoState {
        DRIVE_BACK,
        SHOOT,
        DONE
    }
    private AutoState autoState = AutoState.DRIVE_BACK;

    // ----- Poses -----
    private final Pose startPose =
            new Pose(21.03797468354438, 122.46835443037975, Math.toRadians(180));

    private Pose shootPose;

    private PathChain driveBackPath;

    private void buildPath() {
        shootPose = new Pose(
                startPose.getX() - 24.0,
                startPose.getY(),
                startPose.getHeading()
        );

        driveBackPath = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootPose))
                .setLinearHeadingInterpolation(
                        startPose.getHeading(),
                        shootPose.getHeading()
                )
                .build();
    }

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(startPose);

        pathTimer = new Timer();
        shotTimer = new Timer();
        opModeTimer = new Timer();

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        kicker = hardwareMap.get(Servo.class, "kicker");
        kicker.setPosition(axonStart);

        buildPath();
    }

    @Override
    public void start() {
        pathTimer.resetTimer();
        shotTimer.resetTimer();
        follower.followPath(driveBackPath, true);
        autoState = AutoState.DRIVE_BACK;
    }

    @Override
    public void loop() {
        follower.update();
        updateAxon();

        switch (autoState) {
            case DRIVE_BACK:
                // spin up while driving
                shooter.setPower(0.9);

                if (!follower.isBusy() && opModeTimer.getElapsedTimeSeconds()>2) {
                    autoState = AutoState.SHOOT;
                    shotTimer.resetTimer();
                }
                break;

            case SHOOT:
                shooter.setPower(0.9);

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
                } else {
                    shooter.setPower(0);
                    intake.setPower(0);
                    autoState = AutoState.DONE;
                }
                break;

            case DONE:
                // idle
                break;
        }

        telemetry.addData("State", autoState);
        telemetry.addData("X", follower.getPose().getX());
        telemetry.addData("Balls Left", ballsRemaining);
        telemetry.update();
    }

    private void updateAxon() {
        switch (axonState) {
            case IDLE:
                break;

            case MOVING_TO_END:
                kicker.setPosition(axonEnd);
                if (axonTime.seconds() > 0.25) {
                    axonTime.reset();
                    axonState = AxonState.WAITING_TO_RETURN;
                }
                break;

            case WAITING_TO_RETURN:
                kicker.setPosition(axonStart);
                if (axonTime.seconds() > 0.25) {
                    axonState = AxonState.IDLE;
                    ballsRemaining--;
                }
                break;
        }
    }
}
