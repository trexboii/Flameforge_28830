package org.firstinspires.ftc.teamcode.teleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name="TwoOpFarmingdale", group="Linear OpMode")
@Configurable
public class TwoOpFarmingdale extends LinearOpMode {
    // --- hardware ---
    private DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    private DcMotor intake;
    private DcMotor turret;
    private DcMotorEx shooter;
    private Servo kicker, hood;
    private IMU imu;

    // Pedro follower
    private Follower follower;

    // timers
    private final ElapsedTime axonTime = new ElapsedTime();
    private ElapsedTime timeSinceLastShot = new ElapsedTime();
    //in seconds
    static private double TIME_BETWEEN_SHOTS = 0.8;
    // safety: maximum time to run intake staging to avoid motor burnout on jams
    static private double MAX_FEED_TIME = 1.0;

    // axon (kicker)
    public static double axonStart = 0.1;
    public static double axonEnd = 0.35;
    private enum AxonState { IDLE, MOVING_TO_END, WAITING_TO_RETURN }
    private AxonState axonState = AxonState.IDLE;

    // 3-ball counter (new)
    private int ballsRemaining = 0;

    // turret + target
    public static double targetX = 12.0;   // field coords (inches)
    public static double targetY = 138.0;

    // turret mechanical constants (use yours)
    public final double TURRET_TEETH = 110.0;
    public final double TURRET_PINION_TEETH = 22.0;
    public final int TURRET_GEAR_RATIO = 3;
    public final int TICKS_PER_MOTOR_ROTATION = 28;

    // computed
    public final double TICKS_PER_TURRET_ROTATION =
            TICKS_PER_MOTOR_ROTATION * TURRET_GEAR_RATIO * (TURRET_TEETH / TURRET_PINION_TEETH);

    // physical turret bounds (signed ticks). Tune to your mechanism.
    // Here we assume turret physically can sweep roughly +/- half rotation; set appropriately.
    public final int TURRET_LIMIT = (int)(TICKS_PER_TURRET_ROTATION / 2.0);

    // hysteresis/dead-zone configuration (degrees)
    public final double DEAD_ZONE_START_DEG = 0.0;
    public final double DEAD_ZONE_END_DEG = 220.0;
    public final double HYSTERESIS_FRAC = 0.35; // fraction of dead zone to use for switching thresholds

    // calculated thresholds (ticks in normalized circle)
    private final int SWITCH_TO_BACK_TICKS = (int)(((DEAD_ZONE_END_DEG * (1.0 - HYSTERESIS_FRAC)) / 360.0) * TICKS_PER_TURRET_ROTATION);
    private final int SWITCH_TO_FRONT_TICKS = (int)(((DEAD_ZONE_END_DEG * HYSTERESIS_FRAC) / 360.0) * TICKS_PER_TURRET_ROTATION);

    private enum TurretSide { FRONT, BACK }
    private TurretSide turretSide = TurretSide.FRONT;

    private boolean turretAuto = false;
    private boolean shooterOn = false;

    // starting pose saved by auto (auto should set TwoOpFarmingdale.startingPose = follower.getPose())
    public static Pose startingPose = null;

    @Override
    public void runOpMode() {
        // --- map hardware (same names as your existing code) ---
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "frontleft");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "backleft");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontright");
        backRightDrive  = hardwareMap.get(DcMotor.class, "backright");

        intake = hardwareMap.get(DcMotor.class, "intake");

        turret = hardwareMap.get(DcMotor.class, "turret");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        kicker = hardwareMap.get(Servo.class, "kicker");
        hood   = hardwareMap.get(Servo.class, "hood");

        imu = hardwareMap.get(IMU.class, "imu");

        // directions - use your original settings
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);
        turret.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);

        // turret encoder mode (do not reset during teleop toggles)
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // IMU init
        RevHubOrientationOnRobot revHubOrientationOnRobot =
                new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));

        // create Pedro follower for TeleOp pose tracking
        follower = Constants.createFollower(hardwareMap);
        // if auto saved a pose, use it; otherwise start at origin
        if (startingPose != null) follower.setStartingPose(startingPose);
        else follower.setStartingPose(new Pose());
        follower.startTeleopDrive(); // allow teleop to update pose via follower

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        imu.resetYaw();
        turret.setPower(0.8);
        hood.setPosition(0.5);

        // main loop
        while (opModeIsActive()) {
            // update Pedro BEFORE using the pose
            follower.update();
            Pose robotPose = follower.getPose();

            // ---------------- DRIVER (gamepad1) - driving only ----------------
            double axial   = -gamepad1.left_stick_y; // forward
            double lateral =  gamepad1.left_stick_x; // strafe
            double yaw     =  gamepad1.right_stick_x; // rotate

            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;

            // normalize wheel power
            double max = Math.max(Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                    Math.max(Math.abs(backLeftPower), Math.abs(backRightPower)));
            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }

            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);

            // ---------------- OPERATOR (gamepad2) ----------------

            // toggle turret auto-aim (do not reset encoder here!)
            if (gamepad2.dpadDownWasPressed()) {
                turretAuto = !turretAuto;
                if (turretAuto) {
                    turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    turret.setPower(0.6); // keep non-zero while running to position
                } else {
                    turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    turret.setPower(0);
                }
            }

            // compute auto-aim if enabled
            if (turretAuto) {
                // 1) field vector to target (Pedro coordinates)
                double dx = targetX - robotPose.getX();
                double dy = targetY - robotPose.getY();
                double fieldAngleToTarget = Math.atan2(dy, dx); // radians

                // 2) robot-relative turret angle (radians)
                double turretAngleRad = fieldAngleToTarget - robotPose.getHeading();
                // keep it in continuous range (we will convert to ticks; do NOT modulo here)
                while (turretAngleRad > Math.PI)  turretAngleRad -= 2.0 * Math.PI;
                while (turretAngleRad < -Math.PI) turretAngleRad += 2.0 * Math.PI;

                // 3) angle -> ticks (signed continuous)
                int targetTicks = (int) Math.round(turretAngleRad / (2.0 * Math.PI) * TICKS_PER_TURRET_ROTATION);

                // 4) normalized current position for decision (circular)
                int currentNorm = normalize(turret.getCurrentPosition());

                // 5) hysteresis side-switch (use normalized ticks)
                if (turretSide == TurretSide.FRONT && currentNorm > SWITCH_TO_BACK_TICKS) {
                    turretSide = TurretSide.BACK;
                } else if (turretSide == TurretSide.BACK && currentNorm < SWITCH_TO_FRONT_TICKS) {
                    turretSide = TurretSide.FRONT;
                }

                // 6) if BACK, add 180° (half rotation) in continuous tick space (do NOT normalize here)
                if (turretSide == TurretSide.BACK) {
                    targetTicks += (int)(TICKS_PER_TURRET_ROTATION / 2.0);
                }

                // 7) clamp to physical signed limits (safety)
                int clamped = Math.max(-TURRET_LIMIT, Math.min(TURRET_LIMIT, targetTicks));

                // 8) apply target (RUN_TO_POSITION must have non-zero power)
                turret.setTargetPosition(clamped);
                // ensure power is non-zero (kept at toggle time, but refresh if needed)
                if (turret.getMode() == DcMotor.RunMode.RUN_TO_POSITION && turret.getPower() == 0) {
                    turret.setPower(0.6);
                }
            } else {
                double manual = -gamepad2.right_stick_x;
                // manual turret control (operator)
                if (Math.abs(manual)>0.05){
                    turret.setPower(0.7*gamepad2.right_stick_x);
                } else {
                    if (turret.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
                        turret.setPower(0);
                    }
                }
            }

            // ---------------- Intake control ----------------
            boolean autoShooting = ballsRemaining > 0;

            // intake (driver): RT in, LT out -- but only when NOT auto-shooting.
            if (!autoShooting) {
                if (gamepad1.left_trigger > 0) {
                    intake.setPower(-gamepad1.left_trigger);

                }
                else if (gamepad2.right_trigger>0){
                    intake.setPower(gamepad2.right_trigger);
                }
                else if (gamepad1.right_trigger>0) {
                    intake.setPower(gamepad1.right_trigger);
                }
                else {
                    intake.setPower(-gamepad2.left_trigger);
                }
            }
            // if autoShooting, auto logic below will set intake power (staging or stopped)

            // shooter toggle (operator A)
            if (gamepad2.aWasPressed()) shooterOn = !shooterOn;
            shooter.setPower(shooterOn ? 0.9 : 0.0);

            // hood adjust (operator B/X)
            if (gamepad2.bWasPressed()) {
                hood.setPosition(Math.min(1.0, hood.getPosition() + 0.05));
            }
            if (gamepad2.xWasPressed()) {
                hood.setPosition(Math.max(0.0, hood.getPosition() - 0.05));
            }

            // ----- Auto 3-ball sequence trigger (operator LB) -----
            // Start 3-ball auto sequence: prime timer and set counter.
            if (gamepad2.leftBumperWasPressed() && axonState == AxonState.IDLE) {
                ballsRemaining = 3;
                timeSinceLastShot.reset(); // start staging timer
            }

            // ----- Auto-shoot staging & feed logic (NEW) -----
            // If we are auto-shooting and kicker is IDLE, we stage the next ball by running intake
            // until TIME_BETWEEN_SHOTS has elapsed, then stop intake and fire the kicker.
            if (ballsRemaining > 0 && axonState == AxonState.IDLE) {
                // If we recently fired, timeSinceLastShot measures time since last completed shot.
                // While it's less than TIME_BETWEEN_SHOTS, run intake to feed/stage the next ball,
                // but only up to MAX_FEED_TIME to avoid motor burnout on jams.
                double stagedSeconds = timeSinceLastShot.seconds();
                if (stagedSeconds < TIME_BETWEEN_SHOTS) {
                    // stage ball (run intake)
                    if (stagedSeconds < MAX_FEED_TIME) {
                        intake.setPower(1.0);
                    } else {
                        // Too long staging -> stop intake and wait; will attempt again next loop.
                        intake.setPower(0.0);
                    }
                } else {
                    // TIME_BETWEEN_SHOTS has elapsed -> fire
                    intake.setPower(0.0);
                    kicker.setPosition(axonEnd);
                    axonTime.reset();
                    axonState = AxonState.MOVING_TO_END;
                }
            }

            // axon / kicker (operator RB) - basic timed cycle (unchanged but extended to decrement ballsRemaining)
            if (gamepad2.rightBumperWasPressed() && axonState == AxonState.IDLE) {
                kicker.setPosition(axonEnd);
                axonTime.reset();
                axonState = AxonState.MOVING_TO_END;
            }
            if (axonState == AxonState.MOVING_TO_END && axonTime.milliseconds() >= 250) {
                kicker.setPosition(axonStart);
                axonTime.reset();
                axonState = AxonState.WAITING_TO_RETURN;
            }
            if (axonState == AxonState.WAITING_TO_RETURN && axonTime.milliseconds() >= 250) {
                // Completed one kick cycle.
                // If we're in an auto 3-ball sequence, decrement and reset the inter-shot timer.
                if (ballsRemaining > 0) {
                    ballsRemaining--;
                    timeSinceLastShot.reset();
                }
                axonState = AxonState.IDLE;
            }

            // telemetry
            telemetry.addData("pose", "%.1f, %.1f, %.2f", robotPose.getX(), robotPose.getY(), robotPose.getHeading());
            telemetry.addData("turretMode", turret.getMode());
            telemetry.addData("turretSide", turretSide);
            telemetry.addData("turretRaw", turret.getCurrentPosition());
            telemetry.addData("turretNorm", normalize(turret.getCurrentPosition()));
            telemetry.addData("turretAuto", turretAuto);
            telemetry.addData("shooterOn", shooterOn);
            telemetry.addData("ballsRemaining", ballsRemaining);
            telemetry.addData("axonState", axonState);
            telemetry.addData("timeSinceLastShot", "%.2f", timeSinceLastShot.seconds());
            telemetry.addData("left stick x", gamepad2.left_stick_x);
            telemetry.update();
        }
    }

    // normalize encoder into [0, fullRotation)
    private int normalize(int ticks) {
        int full = (int)Math.round(TICKS_PER_TURRET_ROTATION);
        int mod = ticks % full;
        return (mod < 0) ? mod + full : mod;
    }
}
