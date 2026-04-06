package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Shooter {
    private DcMotorEx shooter, shooter2;
    private final ElapsedTime ShooterPIDTimer = new ElapsedTime();
    private double shotTime = 0.00;
    private final ElapsedTime motorRecoveryTime = new ElapsedTime();
    private boolean shooterOn = false;
    public static double kPs = 0.0001;
    public static double kDs = 0;
    public static double kFs = 0.000213;
    public double lastErrorRPM = 0;
    public static double targetRPM = 2900;
    private double ticksPerRev = 28;
    double currentRPM;
    boolean running = false;
    boolean halfSpeed = false;
    public Shooter(HardwareMap hardwareMap){
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
    }
    public boolean isAtSpeed(){return currentRPM>targetRPM-250;}
    public boolean isAtFarSpeed(){return currentRPM>targetRPM-400;}
    public void toggle(){running = !running;}
    public boolean on(){return running;}
    public void turnOn(){ running = true;}
    public void turnOff(){running = false;}
    public double getTargetRPM(){return targetRPM;}
    public void setTargetRPM(double RPM){targetRPM=RPM;}
    public double getPower(){return shooter.getPower();}
    public void toggleHalfSpeed(){
        if (!halfSpeed){
            targetRPM = 2000;
        }
        else {
            targetRPM = 3000;
        }
        halfSpeed = !halfSpeed;
    }
    public double getCurrentRPM(){
        return (shooter.getVelocity() / ticksPerRev) * 60.0;
    }
    public void update(){
        currentRPM = getCurrentRPM();
        double error = targetRPM - currentRPM;
        if (ShooterPIDTimer.seconds()>0.01) {
            double Sd = (error - lastErrorRPM) / ShooterPIDTimer.seconds();
            double shooterpower = kPs * error + kDs * Sd + kFs*targetRPM;
            shooterpower = Math.max(-1.0, Math.min(1.0, shooterpower));
            if(running) {
                shooter.setPower(shooterpower);
                shooter2.setPower(shooterpower);
            }
            else{
                shooter.setPower(0);
                shooter2.setPower(0);
            }
            lastErrorRPM = error;
            ShooterPIDTimer.reset();
        }

    }
}
