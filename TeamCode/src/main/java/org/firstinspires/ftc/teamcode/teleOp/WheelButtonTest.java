package org.firstinspires.ftc.teamcode.teleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Wheel Button Test")
public class WheelButtonTest extends LinearOpMode {

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    @Override
    public void runOpMode() {

        // Motor mapping (same names as your main TeleOp)
        frontLeft  = hardwareMap.get(DcMotor.class, "frontleft");
        backLeft   = hardwareMap.get(DcMotor.class, "backleft");
        frontRight = hardwareMap.get(DcMotor.class, "frontright");
        backRight  = hardwareMap.get(DcMotor.class, "backright");

        // Same directions as Farmingdale
        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.FORWARD);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        telemetry.addLine("Ready: X FL | Y FR | A BL | B BR");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // X → Front Left
            frontLeft.setPower(gamepad1.x ? 0.8 : 0.0);

            // Y → Front Right
            frontRight.setPower(gamepad1.y ? 0.8 : 0.0);

            // A → Back Left
            backLeft.setPower(gamepad1.a ? 0.8 : 0.0);

            // B → Back Right
            backRight.setPower(gamepad1.b ? 0.8 : 0.0);

            telemetry.addData("FL (X)", gamepad1.x);
            telemetry.addData("FR (Y)", gamepad1.y);
            telemetry.addData("BL (A)", gamepad1.a);
            telemetry.addData("BR (B)", gamepad1.b);
            telemetry.update();
        }
    }
}
