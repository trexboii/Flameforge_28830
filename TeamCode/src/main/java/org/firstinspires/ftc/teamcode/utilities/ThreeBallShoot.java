package org.firstinspires.ftc.teamcode.utilities;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Hood;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Kicker;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
@Configurable
public class ThreeBallShoot {
    public int ballsRemaining = 0;
    public boolean autoShooting = false;
    private Kicker kicker;
    private Intake intake;
    private Hood hood;
    private Turret turret;
    private Shooter shooter;
    private boolean firstShot = true;
    private ElapsedTime timeSinceLastShot = new ElapsedTime();
    private static double STAGING_TIME = 1;
    public static double timeBetweenShots = 1;

    public ThreeBallShoot(Intake intake, Hood hood, Kicker kicker, Turret turret, Shooter shooter){
        this.kicker = kicker;
        this.intake = intake;
        this.hood = hood;
        this.turret = turret;
        this.shooter = shooter;
    }
    public void startShootingSequence(){
        ballsRemaining = 3;
        firstShot=true;
        autoShooting=true;
        timeSinceLastShot.reset();
    }
    public boolean isRunning(){return autoShooting;}
    public void off(){autoShooting = false;}
    public void shoot(){
        intake.setIntakePower(0);
        kicker.kick();
        timeSinceLastShot.reset();
        ballsRemaining--;
    }
    public void update(){
        if(!autoShooting){
            return;
        }
        if(ballsRemaining <= 0){
            autoShooting = false;
            intake.setIntakePower(0);
            return;
        }
        if (!kicker.isBusy()){
            shooter.turnOn();
            if (!shooter.isAtSpeed()){
                return;
            }
            if (firstShot&&timeSinceLastShot.seconds()>1){
                shoot();
                firstShot = false;
            }
            else{
                if(timeSinceLastShot.seconds()>timeBetweenShots){
                    shoot();
                }
                else if ( timeSinceLastShot.seconds()>0.2 && timeSinceLastShot.seconds()<STAGING_TIME){
                    intake.setIntakePower(0.8);
                }
                else{
                    intake.setIntakePower(0);
                }
            }
        }
    }
}
