package org.firstinspires.ftc.teamcode.teleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
@TeleOp(name = "testTeleOp", group="OpMode")
public class TestTeleOp extends OpMode {
    public double test1 = 300.49;
    public DcMotor intake;
    public void init(){
        intake = hardwareMap.get(DcMotor.class, "intake");
    }
    public void loop() {
        if (gamepad1.right_trigger>0){
            intake.setPower(gamepad1.right_trigger);
        } else{
            intake.setPower(0);
        }
    }
    public void stop() {

    }
    public double test2 (double Kaleib){
        return test1 % Kaleib*Kaleib;
    }
}
