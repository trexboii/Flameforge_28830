package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.teleop.Princeton;

@Autonomous(name = "wAuto")
public class wAuto extends LinearOpMode {
    private Servo testAxon = null;
    private ElapsedTime axonTime = new ElapsedTime();
    private ElapsedTime shootTime = new ElapsedTime();
    private DcMotor frontLeftDrive;
    private DcMotor backLeftDrive;
    private DcMotor frontRightDrive;
    private DcMotor backRightDrive;
    private CRServo siliRight = null;
    private CRServo siliLeft = null;
    private CRServo transferL = null;
    private DcMotor transferR = null;
    private DcMotor intake = null;
    private DcMotorEx shooter = null;
    public static double axonStart = 0.1;
    public static double axonEnd = 0.32;
    private enum AxonState { IDLE,MOVING_TO_END, WAITING_TO_RETURN};
    private wAuto.AxonState axonState = wAuto.AxonState.IDLE;

    @Override
    public void runOpMode() {

        // Map motors
        frontLeftDrive = hardwareMap.get(DcMotor.class, "frontleft");
        backLeftDrive  = hardwareMap.get(DcMotor.class, "backleft");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontright");
        backRightDrive  = hardwareMap.get(DcMotor.class, "backright");
        siliRight = hardwareMap.get(CRServo.class,"siliRight");
        siliLeft = hardwareMap.get(CRServo.class,"siliLeft");
        transferL = hardwareMap.get(CRServo.class,"transferL");
        transferR = hardwareMap.get(DcMotor.class,"transferR");
        intake = hardwareMap.get(DcMotor.class,"intake");
        shooter = hardwareMap.get(DcMotorEx.class,"shooter");
        testAxon = hardwareMap.get(Servo.class,"test");
        // Your drive directions
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);


        telemetry.addData("Status", "Ready");
        telemetry.update();
        waitForStart();

        if (opModeIsActive()) {

            // Example usage:
            shooter.setPower(0.9);
            driveBackward(0.8,500);
            intake.setPower(1);
            transferR.setPower(1);
            transferL.setPower(1);
            siliLeft.setPower(-1);
            siliRight.setPower(1);
            shootTime.reset();
            if (shootTime.milliseconds()>=1000) {
                testAxon.setPosition(axonEnd);   // start moving to end
                axonTime.reset();                // start timer
                axonState = wAuto.AxonState.MOVING_TO_END;
            }

// state machine updates each loop
            if (axonState == wAuto.AxonState.MOVING_TO_END) {
                // wait for servo to physically reach end (adjust time as needed)
                if (axonTime.milliseconds() >= 300) {
                    // now move back
                    testAxon.setPosition(axonStart);
                    axonTime.reset();
                    axonState = wAuto.AxonState.WAITING_TO_RETURN;
                }
            }

            else if (axonState == wAuto.AxonState.WAITING_TO_RETURN) {
                if (axonTime.milliseconds() >= 300) {
                    axonState = wAuto.AxonState.IDLE;   // finished cycle
                }
            }

            stopDrive();
        }
    }

    // -------------------------
    // Movement helper functions
    // -------------------------

    public void driveForward(double power, long timeMs) {
        setDrivePower(power, power, power, power);
        sleep(timeMs);
        stopDrive();
    }

    public void driveBackward(double power, long timeMs) {
        setDrivePower(-power, -power, -power, -power);
        sleep(timeMs);
        stopDrive();
    }

    public void strafeLeft(double power, long timeMs) {
        // Mecanum strafe left
        setDrivePower(-power, power, power, -power);
        sleep(timeMs);
        stopDrive();
    }

    public void strafeRight(double power, long timeMs) {
        // Mecanum strafe right
        setDrivePower(power, -power, -power, power);
        sleep(timeMs);
        stopDrive();
    }

    public void stopDrive() {
        setDrivePower(0, 0, 0, 0);
    }

    private void setDrivePower(double fl, double bl, double fr, double br) {
        frontLeftDrive.setPower(fl);
        backLeftDrive.setPower(bl);
        frontRightDrive.setPower(fr);
        backRightDrive.setPower(br);
    }
}
