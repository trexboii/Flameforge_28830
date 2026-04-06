package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Kicker {
    private Servo kicker;
    public ElapsedTime timer = new ElapsedTime();
    private enum State {
        IDLE,
        EXTENDING,
        RETRACTING
    }
    private State state = State.IDLE;
    public static double start = 0.5;
    public static double end = 0.75;
    public Kicker(HardwareMap hardwareMap){
        kicker = hardwareMap.get(Servo.class,"kicker");
        kicker.setPosition(start);
    }
    public void kick(){
        if ( state == State.IDLE){
            kicker.setPosition(end);
            timer.reset();
            state = State.EXTENDING;
        }
    }
    public void update(){
        switch (state){
            case EXTENDING:
                if (timer.milliseconds()>200) {
                    timer.reset();
                    kicker.setPosition(start);
                    state = State.RETRACTING;
                }
                break;
            case RETRACTING:
                if (timer.milliseconds()>200){
                    timer.reset();
                    state = State.IDLE;
                }
                break;
        }
    }
    public boolean isBusy(){
        return state != State.IDLE;
    }
}
