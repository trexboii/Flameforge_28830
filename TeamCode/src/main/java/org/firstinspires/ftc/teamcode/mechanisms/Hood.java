package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Hood {
    double hoodPosition = 0.4;
    double prevHoodPos = 0.4;
    double incriment = 0.05;
    public Servo hood;
    public Hood(HardwareMap hardwareMap){
        hood = hardwareMap.get(Servo.class,"hood");
    }
    public void incrementUp(){
        hoodPosition += incriment;
    }
    public void init(){
        hood.setPosition(0.5);
    }
    public void incrementDown(){
        hoodPosition -= incriment;
    }
    public double getHoodPosition(){
        return hoodPosition;
    }
    public void setFarZone(){
        hoodPosition=0.8;
    }
    public void setCloseZone(){
        hoodPosition=0.5;
    }
    public void setHoodPosition(double hoodPosition) {
        this.hoodPosition = hoodPosition;
    }
    public void update(){
        if (hoodPosition != prevHoodPos) {
            hood.setPosition(hoodPosition);
        };
        prevHoodPos = hoodPosition;
    }
}
