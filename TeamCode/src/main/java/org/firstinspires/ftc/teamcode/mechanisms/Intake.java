package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.teleOp.TwoOpFarmingdale;

public class Intake {
    private DcMotor intake;
    double intakePower;
    public Intake(HardwareMap hardwareMap){
        intake = hardwareMap.get(DcMotor.class,"intake");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
    }
    public void setIntakePower(double power){
        this.intakePower = power;
    }
    public double getIntakePower(){return intakePower;}
    public void update(){
        intake.setPower(intakePower);
    }
}
