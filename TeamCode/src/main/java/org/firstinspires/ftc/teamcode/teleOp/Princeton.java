package org.firstinspires.ftc.teamcode.teleOp;

import static org.firstinspires.ftc.teamcode.pedroPathing.Tuning.follower;

import com.bylazar.configurables.annotations.Configurable;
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

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

@Disabled
@TeleOp(name="Princeton", group="Linear OpMode")
@Configurable
public class Princeton extends LinearOpMode {
    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime axonTime = new ElapsedTime();
    private DcMotor frontLeftDrive;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotor intake = null;
    private CRServo transferL = null;
    private Limelight3A limelight = null;
    private IMU imu = null;
    private DcMotor transferR = null;

    private DcMotorEx shooter = null;
    private CRServo transferBack = null;
    private Servo testAxon = null;
    private CRServo siliRight = null;
    private CRServo siliLeft = null;
    public static double axonStart = 0.85;
    public static double axonEnd = 1;
    private enum AxonState { IDLE,MOVING_TO_END, WAITING_TO_RETURN};
    private AxonState axonState = AxonState.IDLE;
    @Override
    public void runOpMode(){
        frontLeftDrive = hardwareMap.get(DcMotor.class, "frontleft");
        backLeftDrive = hardwareMap.get(DcMotor.class, "backleft");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontright");
        backRightDrive = hardwareMap.get(DcMotor.class, "backright");
        intake = hardwareMap.get(DcMotor.class,"intake");
        shooter = hardwareMap.get(DcMotorEx.class,"shooter");
        transferL = hardwareMap.get(CRServo.class,"transferL");
        transferR = hardwareMap.get(DcMotor.class,"transferR");
        transferBack = hardwareMap.get(CRServo.class,"transferBack");
        limelight = hardwareMap.get(Limelight3A.class,"limelight");
        imu = hardwareMap.get(IMU.class,"imu");
        testAxon = hardwareMap.get(Servo.class,"test");
        siliRight = hardwareMap.get(CRServo.class,"siliRight");
        siliLeft = hardwareMap.get(CRServo.class,"siliLeft");
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.REVERSE);
        transferR.setDirection(DcMotor.Direction.REVERSE);
        // Wait for the game to start (driver presses START)
        RevHubOrientationOnRobot revHubOrientationOnRobot = new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));
        boolean runTurret = true;
        boolean axonMoving = false;
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        follower.setStartingPose(
                Farmingdale.startingPose == null ? new Pose() : Farmingdale.startingPose
        );

        waitForStart();
        runtime.reset();
        limelight.start();

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            double max;

            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral =  gamepad1.left_stick_x;
            double yaw     =  gamepad1.right_stick_x;

            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            double frontLeftPower  = axial - lateral - yaw;  // left motor reversed
            double backLeftPower   = axial + lateral - yaw;  // left motor reversed
            double frontRightPower = axial + lateral + yaw;
            double backRightPower  = axial - lateral + yaw;
            double intakePower;
            double impellerPower;
            double tx = 0.00;
            double ty =0.00;
            double ta=0.00;
            YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
            limelight.updateRobotOrientation(orientation.getYaw());
            LLResult llResult = limelight.getLatestResult();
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

            //set up shooter velocity targeting
            double ticksPerRev = shooter.getMotorType().getTicksPerRev();
            double targetRPM = 180;
            double ticksPerSecond = (targetRPM/60)* ticksPerRev;
            double currentRPM = (shooter.getVelocity() / ticksPerRev) * 60.0;

            //intake and such
            //shoot
            if (gamepad1.right_bumper){
                transferR.setPower(1);
                transferL.setPower(1);
                transferBack.setPower(1);
                siliLeft.setPower(-1);
                siliRight.setPower(1);
            }
            else if(gamepad1.y){
                siliRight.setPower(-1);
                siliLeft.setPower(1);
                transferL.setPower(-1);
                transferR.setPower(-1);
            }
            else {
                transferBack.setPower(0);
                transferL.setPower(0);
                transferR.setPower(0);
                siliLeft.setPower(0);
                siliRight.setPower(0);
            }
            if(gamepad1.y){
                intake.setPower(-1);
            }
            else {
                intake.setPower(gamepad1.right_trigger);
            }
            // Send calculated power to wheels
            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);
            //determine when to run transfer
            if (Math.abs(currentRPM-targetRPM) < (targetRPM*0.1)) {
                //transferL.setPower(1);
                //transferR.setPower(1);
                //transferBack.setPower(1);
            }
            //Tx is horizontal offset, Ty is vertical, Ta is distance
            if (llResult != null && llResult.isValid()) {
                Pose3D botPose = llResult.getBotpose_MT2();
                tx=llResult.getTx();
                ty=llResult.getTy();
                ta=llResult.getTa();
                telemetry.addData("Tx", llResult.getTx());
                telemetry.addData("Ty", llResult.getTy());
                telemetry.addData("Ta", llResult.getTa());
            }
            // ===== AXON STATE MACHINE WITH TIMER =====
            if (gamepad1.dpadRightWasPressed() && axonState == AxonState.IDLE) {
                testAxon.setPosition(axonEnd);   // start moving to end
                axonTime.reset();                // start timer
                axonState = AxonState.MOVING_TO_END;
            }

// state machine updates each loop
            if (axonState == AxonState.MOVING_TO_END) {
                // wait for servo to physically reach end (adjust time as needed)
                if (axonTime.milliseconds() >= 300) {
                    // now move back
                    testAxon.setPosition(axonStart);
                    axonTime.reset();
                    axonState = AxonState.WAITING_TO_RETURN;
                }
            }

            else if (axonState == AxonState.WAITING_TO_RETURN) {
                if (axonTime.milliseconds() >= 300) {
                    axonState = AxonState.IDLE;   // finished cycle
                }
            }

            if(gamepad1.left_bumper) {
                if (tx>1){
                    turnLeft();
                    telemetry.addData("LL Function", "turning right");
                }
                if (tx<-1){
                    turnRight();
                    telemetry.addData("LL Function", "turning left");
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
            // Show the elapsed game time and RPM.
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Target RPM",targetRPM);
            telemetry.addData("Actual RPM",currentRPM);
            telemetry.update();
        }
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
