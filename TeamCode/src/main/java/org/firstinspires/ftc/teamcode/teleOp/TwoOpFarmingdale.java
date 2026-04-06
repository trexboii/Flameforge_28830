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
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name="TwoOpFarmingdale", group="Linear OpMode")
@Configurable
public class TwoOpFarmingdale extends LinearOpMode {
    // --- hardware ---
    private DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    private DcMotor intake;
    private DcMotor turret;
    private DcMotorEx shooter, shooter2;
    private Servo kicker, hood;
    private IMU imu;

    // Pedro follower
    private Follower follower;

    // timers
    private final ElapsedTime axonTime = new ElapsedTime();
    private ElapsedTime timeSinceLastShot = new ElapsedTime();
    private final ElapsedTime PIDTimer = new ElapsedTime();
    private final ElapsedTime ShooterPIDTimer = new ElapsedTime();
    private final ElapsedTime elapsedTime = new ElapsedTime();
    private final ElapsedTime motorRecoveryTime = new ElapsedTime();

    private double shotTime = 0.00;

    //in seconds
    static private double TIME_BETWEEN_SHOTS = 0.5;
    // safety: maximum time to run intake staging to avoid motor burnout on jams
    static private double MAX_FEED_TIME = 1.0;

    // axon (kicker)
    public static double axonStart = 0.5;
    public static double axonEnd = 0.75;
    private enum AxonState { IDLE, MOVING_TO_END, WAITING_TO_RETURN }
    private AxonState axonState = AxonState.IDLE;

    // 3-ball counter (new)
    private int ballsRemaining = 0;

    // turret + target
    public static double targetX = 8.8;   // field coords (inches)
    public static double targetY = 144.0;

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
    public final int DEAD_ZONE_START = 250;
    public final int DEAD_ZONE_END = 420;
    public double distanceToTarget;
    private double turretAngleRad;
    private enum TurretSide { AIMING, HOLD_FRONT, HOLD_BACK}
    private TurretSide turretSide = TurretSide.AIMING;
    private TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

    private boolean turretAuto = false;
    private boolean shooterOn = false;
    private boolean hasRumbled = false;
    private boolean timeShot = false;
    private boolean firstShot = false;


    // starting pose saved by auto (auto should set TwoOpFarmingdale.startingPose = follower.getPose())
    public static Pose startingPose = null;
    public static double kP = 0.005;
    public static double kD = 0;
    public static double kF = 0.075;
    public static double kPs = 0.0001;
    public static double kDs = 0;
    public static double kFs = 0.000213;
    public double lastError = 0;
    public double lastErrorRPM = 0;
    public static double targetRPM = 3500;
    private double filteredTargetTicks = 0;
    private double dx;
    private double dy;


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
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");


        kicker = hardwareMap.get(Servo.class, "kicker");
        hood   = hardwareMap.get(Servo.class, "hood");

        imu = hardwareMap.get(IMU.class, "imu");

        // directions - use your original settings
        frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        intake.setDirection(DcMotor.Direction.FORWARD);
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);

        // turret encoder mode (do not reset during teleop toggles)
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // IMU init
        RevHubOrientationOnRobot revHubOrientationOnRobot =
                new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));

        // create Pedro follower for TeleOp pose tracking
        follower = Constants.createFollower(hardwareMap);
        // if auto saved a pose, use it; otherwise start at origin
        if (startingPose != null) follower.setStartingPose(startingPose);
        else follower.setStartingPose(new Pose(20.861167002012074,122.26961770623743,Math.toRadians(136)));
        follower.startTeleopDrive(); // allow teleop to update pose via follower

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        imu.resetYaw();
        turret.setPower(0);
        hood.setPosition(0.4);
        elapsedTime.reset();
        kicker.setPosition(0.5);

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
            if (gamepad2.dpadDownWasPressed()) {
                turretAuto = !turretAuto;
            }
            if (gamepad2.y){
                turret.setPower(-0.3);
            }
            // toggle turret auto-aim (do not reset encoder here!)
            if (turretAuto) {
                updateTurretAuto(follower.getPose());
            }
            else {
                double manual = gamepad2.right_stick_x;
                double current = normalize(turret.getCurrentPosition());

                if (Math.abs(manual) > 0.05) {

                    boolean atBackLimit  = current <= DEAD_ZONE_END;
                    boolean atFrontLimit = current >=  DEAD_ZONE_START;

                    boolean pushingFurtherBack  = atBackLimit  && manual < 0;
                    boolean pushingFurtherFront = atFrontLimit && manual > 0;

                    if (pushingFurtherBack || pushingFurtherFront) {
                        turret.setPower(0);
                    } else {
                        turret.setPower(0.8 * manual);
                    }

                } else {
                    turret.setPower(0);
                }

            }

            // ---------------- Intake control ----------------
            boolean autoShooting = ballsRemaining > 0;

            // intake (driver): RT in, LT out -- but only when NOT auto-shooting.
            if (!autoShooting && axonState == AxonState.IDLE) {
                if (gamepad2.right_trigger>0){
                    intake.setPower(gamepad2.right_trigger);
                }
                else if (gamepad1.left_trigger>0){

                    intake.setPower(0.2);
                }
                else if (gamepad2.left_trigger>0) {
                    intake.setPower(-gamepad2.left_trigger);
                }
                else {
                    intake.setPower(gamepad1.right_trigger);
                }
            }
            else if ( !autoShooting && axonState != AxonState.IDLE){
                intake.setPower(0);
            }
            // if autoShooting, auto logic below will set intake power (staging or stopped)

            // shooter toggle (operator A)
            if (gamepad2.aWasPressed()) {
                shooterOn = !shooterOn;
                ShooterPIDTimer.reset();
            }
            double ticksPerRev = 28;
            double ticksPerSecond = (targetRPM/60)* ticksPerRev;
            double currentRPM = (shooter.getVelocity() / ticksPerRev) * 60.0;
            dx = targetX - robotPose.getX();
            dy = targetY - robotPose.getY();
            distanceToTarget = Math.sqrt((dy*dy)+(dx*dx));
            if (shooterOn){
                setShooterSpeed(targetRPM,currentRPM);
            }
            else{
                shooter.setPower(0);
                shooter2.setPower(0);
            }

            // hood adjust (operator B/X)
            if (gamepad2.bWasPressed()) {
                hood.setPosition(Math.min(1.0, hood.getPosition() + 0.05));
            }
            if (gamepad2.xWasPressed()) {
                hood.setPosition(Math.max(0.0, hood.getPosition() - 0.05));
            }
            if (gamepad2.dpadUpWasPressed()){
                axonState=AxonState.MOVING_TO_END;
            }

            // ----- Auto 3-ball sequence trigger (operator LB) -----
            // Start 3-ball auto sequence: prime timer and set counter.
            if (gamepad2.leftBumperWasPressed() && axonState == AxonState.IDLE) {
                ballsRemaining = 3;
                firstShot = true;
            }

            // ----- Auto-shoot staging & feed logic (NEW) -----
            // If we are auto-shooting and kicker is IDLE, we stage the next ball by running intake
            // until TIME_BETWEEN_SHOTS has elapsed, then stop intake and fire the kicker.
            if (ballsRemaining > 0 && axonState == AxonState.IDLE) {

                boolean rpmReady = Math.abs(currentRPM - targetRPM) <= 100;

                // FIRST SHOT: shoot immediately when RPM is ready
                if (firstShot) {
                    intake.setPower(0.0);

                    if (rpmReady) {
                        kicker.setPosition(axonEnd);
                        axonTime.reset();
                        axonState = AxonState.MOVING_TO_END;

                        firstShot = false;
                        ballsRemaining--;
                        timeSinceLastShot.reset();
                    }

                } else {
                    // NORMAL STAGING BETWEEN SHOTS

                    double stagedSeconds = timeSinceLastShot.seconds();

                    if (stagedSeconds < TIME_BETWEEN_SHOTS) {

                        if (stagedSeconds < MAX_FEED_TIME) {
                            intake.setPower(1.0);
                        } else {
                            intake.setPower(0.0);
                        }

                    } else {
                        intake.setPower(0.0);

                        if (rpmReady) {
                            kicker.setPosition(axonEnd);
                            axonTime.reset();
                            axonState = AxonState.MOVING_TO_END;

                            ballsRemaining--;
                            timeSinceLastShot.reset();
                        }
                    }
                }
            }


            // axon / kicker (operator RB) - basic timed cycle (unchanged but extended to decrement ballsRemaining)
            if (gamepad2.rightBumperWasPressed() && axonState == AxonState.IDLE) {
                kicker.setPosition(axonEnd);
                axonTime.reset();
                axonState = AxonState.MOVING_TO_END;
            }
            if (axonState == AxonState.MOVING_TO_END && axonTime.milliseconds() >= 200) {
                kicker.setPosition(axonStart);
                axonTime.reset();
                motorRecoveryTime.reset();
                timeShot = true;
                axonState = AxonState.WAITING_TO_RETURN;
            }
            if (axonState == AxonState.WAITING_TO_RETURN && axonTime.milliseconds() >= 200) {
                // Completed one kick cycle.
                // If we're in an auto 3-ball sequence, decrement and reset the inter-shot timer.
                if (ballsRemaining > 0) {
                    timeSinceLastShot.reset();
                }
                axonState = AxonState.IDLE;
            }

            //shot timer
            if(timeShot && Math.abs(targetRPM-currentRPM)<75){
                timeShot = false;
                shotTime = motorRecoveryTime.seconds();
            }

            //endgame rumble
            if (elapsedTime.seconds()>100 && !hasRumbled){
                hasRumbled = true;
                gamepad1.rumble(1,1,1000);
                gamepad2.rumble(1,1,1000);
            }

            // telemetry
            telemetry.addData("hood position",hood.getPosition());
            telemetry.addData("distance from goal",distanceToTarget);
            panelsTelemetry.addData("Target RPM",targetRPM);
            panelsTelemetry.addData("Actual RPM",currentRPM);
            telemetry.addData("Target RPM",targetRPM);
            telemetry.addData("Actual RPM",currentRPM);
            telemetry.addData("desired ticks",filteredTargetTicks);
            telemetry.addData("Turret angle",turretAngleRad);
            telemetry.addData("Turret Power", turret.getPower());
            telemetry.addData("Shot Recovery Time", shotTime);
            telemetry.addData("Calculated Shooter Motor Power",shooter.getPower());
            telemetry.addData("kicker position",kicker.getPosition());
            telemetry.addData("pose", "%.1f, %.1f, %.2f", robotPose.getX(), robotPose.getY(), robotPose.getHeading());
            telemetry.addData("turretMode", turret.getMode());
            telemetry.addData("turretSide", turretSide);
            telemetry.addData("turretRaw", turret.getCurrentPosition());
            telemetry.addData("turretNorm", normalize(turret.getCurrentPosition()));
            telemetry.addData("turretAuto", turretAuto);
            telemetry.addData("shooterOn", shooterOn);
            telemetry.addData("axonState", axonState);
            telemetry.addData("right stick x", gamepad2.right_stick_x);
            telemetry.update();
            panelsTelemetry.update();
        }
    }

    // ---------------- Helper functions ----------------
    // Normalize ticks to [DEAD_ZONE_START,DEAD_ZONE_END]
    //Which is pretty much 260-0 but we have to trick it and say 260-440
    private double normalize(double ticks) {
        while (ticks < 0){
            ticks += TICKS_PER_TURRET_ROTATION;
        }
        while (ticks >= TICKS_PER_TURRET_ROTATION){
            ticks -= TICKS_PER_TURRET_ROTATION;
        }
        return ticks;
    }

    // Is desired ticks in dead zone (works across wraparound)
    private boolean isInDeadZone(double ticks) {
        double norm = normalize(ticks);

        return norm >= DEAD_ZONE_START && norm <= DEAD_ZONE_END;
    }

    // Determine what edge to clamp to
    private boolean endIsCloser(double ticks){
        return Math.abs(normalize(ticks)-DEAD_ZONE_START) <
                Math.abs(normalize(ticks)-DEAD_ZONE_END);
    }



    // ---------------- Turret Auto-Aim ----------------
    private void updateTurretAuto(Pose robotPose) {
        // Compute target relative to robot
        double fieldAngle = Math.atan2(dy, dx);

        // Convert to robot-relative turret angle (CW positive)
        double desiredRad = - (fieldAngle - robotPose.getHeading());
        double desiredTicks = desiredRad / (2.0 * Math.PI) * TICKS_PER_TURRET_ROTATION;

        //determine what to do
        if (isInDeadZone(desiredTicks)){
            if (endIsCloser(desiredTicks)){
                filteredTargetTicks = normalize(DEAD_ZONE_END);
            }
            else{
                filteredTargetTicks = normalize(DEAD_ZONE_START);
            }
        }
        else{
            filteredTargetTicks = normalize(desiredTicks);
        }


        // PID control
        calculateAndSetMotorPower(filteredTargetTicks, normalize(turret.getCurrentPosition()));
    }



    //did somebody say PID???
    private void calculateAndSetMotorPower(double targetTicks, double currentTicks){

        double error = targetTicks-currentTicks;

        // Error deadband
        if (Math.abs(error) < 5) {
            turret.setPower(0);
            lastError = error;
            PIDTimer.reset();
            return;
        }

        double power = kP * error;

        // static friction compensation
        power += Math.signum(power) * kF;

        power = Math.max(-0.6, Math.min(0.6, power));

        turret.setPower(power);

        lastError = error;
        PIDTimer.reset();
    }

    // PID for flywheel
    private void setShooterSpeed(double targetRPM, double currentRPM){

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
}