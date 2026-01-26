package org.firstinspires.ftc.teamcode.teleOp;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.MotorControlAlgorithm;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name="test", group="Linear OpMode")
@Disabled
public class testOpMode extends LinearOpMode {
    private DcMotor shooter = null;
    private Servo transfer = null;
    private Servo hood = null;
    private DcMotor turret = null;

    @Override
    public void runOpMode(){
        shooter = hardwareMap.get(DcMotor.class,"shooter");
        transfer = hardwareMap.get(Servo.class,"transfer");
        hood = hardwareMap.get(Servo.class,"hood");
        double hoodPos = 0;


        waitForStart();
        while(opModeIsActive()){
            hood.setPosition(hoodPos);
            sleep(1000);
            shooter.setPower(-0.9);
            transfer.setPosition(0);
            sleep(1000);
            transfer.setPosition(0.5);
            if (gamepad1.a) {
                hoodPos += 0.01;
            }
            if (gamepad1.b) {
                hoodPos -= 0.01;
            }
        }
    }
}
