package org.firstinspires.ftc.teamcode.teleOp;


import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name="Farmingdale", group="Linear OpMode")
@Disabled
@Configurable
public class Farmingdale extends LinearOpMode {
    private Follower follower;
    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime axonTime = new ElapsedTime();
    private ElapsedTime timeSinceLastShot = new ElapsedTime();
    //in seconds
    static private double TIME_BETWEEN_SHOTS = 0.8;
    private DcMotor frontLeftDrive;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotor intake = null;
    //private Limelight3A limelight = null;
    private IMU imu = null;
    private DcMotorEx shooter = null;
    private DcMotor turret = null;
    private Servo kicker = null;
    private Servo hood = null;
    public static double axonStart = 0.1;
    public static double axonEnd = 0.35;
    private enum AxonState { IDLE,MOVING_TO_END, WAITING_TO_RETURN};
    private AxonState axonState = AxonState.IDLE;
    public boolean runTurret = true;
    public static double hoodPosition = 0.5;
    public static int DEAD_ZONE_START = 0;
    public static int DEAD_ZONE_END = 220;
    public int SWITCH_TO_BACK = DEAD_ZONE_END-(int)(0.35*DEAD_ZONE_END);
    public int SWITCH_TO_FRONT = DEAD_ZONE_START+(int)(0.35*DEAD_ZONE_END);

    public double targetX = 15;
    public double targetY = 138;

    public double TURRET_TEETH = 110;
    public double TURRET_PINION_TEETH = 22;
    public int TURRET_GEAR_RATIO = 3;
    public int TICKS_PER_MOTOR_ROTATION = 28;
    public double TICKS_PER_TURRET_ROTATION =
            TICKS_PER_MOTOR_ROTATION*TURRET_GEAR_RATIO*(TURRET_TEETH/TURRET_PINION_TEETH);
    public final int TURRET_MIN = 0;
    public final int TURRET_MAX = (int)(TICKS_PER_TURRET_ROTATION / 2);
    public int currentTicks;
    private enum TurretSide {
        FRONT,
        BACK
    }

    private TurretSide turretSide = TurretSide.FRONT;
    public static Pose startingPose;
    private TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    private double ballsRemaining = 0;

    @Override
    public void runOpMode(){
        frontLeftDrive = hardwareMap.get(DcMotor.class, "frontleft");
        backLeftDrive = hardwareMap.get(DcMotor.class, "backleft");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontright");
        backRightDrive = hardwareMap.get(DcMotor.class, "backright");
        frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        intake = hardwareMap.get(DcMotor.class,"intake");
        intake.setDirection(DcMotor.Direction.REVERSE);

        turret = hardwareMap.get(DcMotor.class,"turret");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turret.setDirection(DcMotorSimple.Direction.FORWARD);

        shooter = hardwareMap.get(DcMotorEx.class,"shooter");
        shooter.setDirection(DcMotorEx.Direction.REVERSE);

        //limelight = hardwareMap.get(Limelight3A.class,"limelight");

        imu = hardwareMap.get(IMU.class,"imu");

        kicker = hardwareMap.get(Servo.class,"kicker");
        hood = hardwareMap.get(Servo.class,"hood");


        boolean turretAutoShoot = false;



        // Wait for the game to start (driver presses START)
        RevHubOrientationOnRobot revHubOrientationOnRobot = new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,RevHubOrientationOnRobot.UsbFacingDirection.UP);
        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        follower = Constants.createFollower(hardwareMap);

        if (startingPose != null) {
            follower.setStartingPose(startingPose);
        } else {
            follower.setStartingPose(new Pose());
        }

        follower.startTeleopDrive();


        waitForStart();
        runtime.reset();
        imu.resetYaw();
        //limelight.start();
        turret.setPower(0.8);
        //hood.setPosition(hoodPosition);

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            double max;

            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral =  gamepad1.left_stick_x;
            double yaw     =  gamepad1.right_stick_x;

            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;
            double intakePower;
            follower.update();
            Pose robotPose = follower.getPose();
            double x = robotPose.getX();
            double y = robotPose.getY();
            double heading = robotPose.getHeading();

            boolean autoShooting = ballsRemaining>0;
            //allow user to turn off auto shoot
            if (gamepad1.dpadDownWasPressed()){
                turretAutoShoot= !turretAutoShoot;
                if (!turretAutoShoot){
                    turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    turret.setPower(0);
                }
                else{
                    turret.setTargetPosition(turret.getTargetPosition());
                    turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    turret.setPower(0.7);
                }
            }

            YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
            //for yaw, forward is 0 degrees. Left is positive degrees, right is negative.
            //like unit circle
            // 30,20,10,0,-10,-20,-30 (left is left right is right)
            //for now, fixed degrees for testing purposes
            double roboYaw = orientation.getYaw(AngleUnit.DEGREES);
            //this assumes a static target degree of 20 degrees to the left for testing purposes
            //this accounts for how much the robot has turned
            //encoder should be set such that counterclockwise motion counts up in encoder ticks
            //now, error isn't actually error but the target position in degrees

            //convert the target position to ticks by using a ratio
            if (turretAutoShoot){
                double dx = targetX - robotPose.getX();
                double dy = targetY - robotPose.getY();
                double targetDistance = Math.sqrt(Math.pow(dx,2)+Math.pow(dy,2));
                double targetAngle = Math.toDegrees(Math.atan2(dy, dx));
                double relativeAngle = targetAngle - Math.toDegrees(robotPose.getHeading());
                while(relativeAngle > 180) relativeAngle -= 360;
                while(relativeAngle < -180) relativeAngle += 360;
                int targetTicks = (int)(
                        relativeAngle * TICKS_PER_TURRET_ROTATION / 360.0
                );

                currentTicks = normalize(turret.getCurrentPosition());
                // Decide if we should switch sides
                if (turretSide == TurretSide.FRONT &&
                        currentTicks > SWITCH_TO_BACK) {

                    turretSide = TurretSide.BACK;
                }
                else if (turretSide == TurretSide.BACK &&
                        currentTicks < SWITCH_TO_FRONT) {

                    turretSide = TurretSide.FRONT;
                }

                // Apply side preference
                if (turretSide == TurretSide.BACK) {
                    // flip 180 degrees
                    targetTicks += (int)(TICKS_PER_TURRET_ROTATION / 2);
                }
                targetTicks = Math.max(-TURRET_MAX, Math.min(TURRET_MAX, targetTicks));
                turret.setTargetPosition(targetTicks);
                //HOOD POSITIONAL LOGIC
                hood.setPosition(findHoodPosition(targetDistance));
            }
            else if (gamepad1.dpad_right){
                turret.setPower(-0.8);
            }
            else if (gamepad1.dpad_left){
                turret.setPower(0.8);
            }
            else{
                turret.setPower(0);
            }
            //limelight.updateRobotOrientation(orientation.getYaw());
            //LLResult llResult = limelight.getLatestResult();
            // Normalize the values so no wheel power exceeds 100%
            // This ensures that the robot maintains the desired motion.
            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));



            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }
            // Send calculated power to wheels
            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);

            //set up shooter velocity targeting
            double ticksPerRev = 28;
            double targetRPM = 180;
            double ticksPerSecond = (targetRPM/60)* ticksPerRev;
            double currentRPM = (shooter.getVelocity() / ticksPerRev) * 60.0;

            if (!autoShooting) {
                if (gamepad1.left_trigger > 0) {
                    intake.setPower(-gamepad1.left_trigger);
                } else {
                    intake.setPower(gamepad1.right_trigger);
                }
            }
            //determine when to run transfer
            if (Math.abs(currentRPM-targetRPM) < (targetRPM*0.1)) {
                //turretAutoShoot = true;
            }
            //auto shoot 3 balls
            if (gamepad1.leftBumperWasPressed() && axonState == AxonState.IDLE){
                ballsRemaining = 3;
                timeSinceLastShot.reset();
            }
            if (ballsRemaining>0 && axonState== AxonState.IDLE){
                if (timeSinceLastShot.seconds()>TIME_BETWEEN_SHOTS) {
                    intake.setPower(0);
                    kicker.setPosition(axonEnd);
                    axonTime.reset();
                    axonState = AxonState.MOVING_TO_END;
                }
                else{
                    intake.setPower(1);
                }

            }
            // ===== AXON STATE MACHINE WITH TIMER =====
            if (gamepad1.rightBumperWasPressed()  && axonState == AxonState.IDLE) {
                kicker.setPosition(axonEnd);   // start moving to end
                axonTime.reset();                // start timer
                axonState = AxonState.MOVING_TO_END;
            }

            // state machine updates each loop
            if (axonState == AxonState.MOVING_TO_END) {
                // wait for servo to physically reach end (adjust time as needed)
                if (axonTime.milliseconds() >= 300) {
                    // now move back
                    kicker.setPosition(axonStart);
                    axonTime.reset();
                    axonState = AxonState.WAITING_TO_RETURN;
                }
            }

            else if (axonState == AxonState.WAITING_TO_RETURN) {
                if (axonTime.milliseconds() >= 300) {
                    if (ballsRemaining>0){
                        ballsRemaining--;
                    }
                    timeSinceLastShot.reset();
                    axonState = AxonState.IDLE;   // finished cycle
                }
            }

            if (gamepad1.aWasPressed()){
                runTurret = !runTurret;
            }
            //shooter.setVelocity(ticksPerSecond);
            //**below is for testing purposes**
            if (runTurret){
                shooter.setPower(0.9);
            }
            else{
                shooter.setPower(0);
            }

            if(gamepad1.bWasPressed()){
                hoodPosition+=0.1;
                hood.setPosition(hoodPosition);
            }
            if(gamepad1.xWasPressed()){
                hoodPosition-=0.1;
                hood.setPosition(hoodPosition);
            }
            // Show the elapsed game time and RPM.
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Target RPM",targetRPM);
            telemetry.addData("Actual RPM",currentRPM);
            telemetry.addData("Turret Auto Aim",turretAutoShoot);
            telemetry.addData("Turret Encoder Position", turret.getCurrentPosition());
            telemetry.update();
            panelsTelemetry.addData("Target RPM",targetRPM);
            panelsTelemetry.addData("Actual RPM",currentRPM);
            panelsTelemetry.update();
        }
    }

    private int normalize(int ticks) {
        int intTicksPerRotation = (int) TICKS_PER_TURRET_ROTATION;
        int mod = ticks % intTicksPerRotation;
        return (mod < 0) ? mod + intTicksPerRotation : mod;
    }
    private double findHoodPosition(double z){
        //JUST AN EXAMPLE FOR NOW
        //REPLACE WITH INTERPLUT EQUATION
        return 0.5;
    }

    private void turnLeft(){
        frontRightDrive.setPower(0.5);
        backRightDrive.setPower(0.5);
        frontLeftDrive.setPower(-0.5);
        backLeftDrive.setPower(-0.5);
    }
    private void turnRight(){
        frontRightDrive.setPower(-0.5);
        backRightDrive.setPower(-0.5);
        frontLeftDrive.setPower(0.5);
        backLeftDrive.setPower(0.5);
    }
}
