package org.firstinspires.ftc.teamcode.utilities;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.teamcode.mechanisms.Hood;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;

public class AutoDistance {
    public Shooter shooter;
    public Hood hood;
    public Follower follower;
    public Pose pose;
    public boolean autoDistancing=false;
    public static double targetX;   // field coords (inches)
    public static double targetY;
    public AutoDistance(Shooter shooter, Hood hood, Pose pose, double tx, double ty){
        this.shooter = shooter;
        this.hood = hood;
        this.pose = pose;
        targetX = tx;
        targetY = ty;
    }
    public void off(){
        if (autoDistancing){
            autoDistancing = false;
        }
    }
    public double distanceToTarget(){
        double dx = pose.getX()-targetX;
        double dy=pose.getY()-targetY;
        return Math.sqrt(dx*dx+dy*dy);
    }
    public void toggleAutoDistancing(){
        autoDistancing = !autoDistancing;
        if(!autoDistancing){
            shooter.setTargetRPM(2800);
            hood.setHoodPosition(0.4);
        }
    }
    public void autoRPM(){
        double d = distanceToTarget();
        shooter.setTargetRPM(0.00129852*Math.pow(d,3)-0.264266*d*d+26.32123*d+1746.03648);
    }
    public void autoHoodPos(){
        double d = distanceToTarget();
        hood.setHoodPosition(7.49328E-7 * Math.pow(d, 3)
                - (0.000155016 * Math.pow(d, 2))
                + (0.013504 * d)
                - 0.00339345);
    }
    public double getCalculatedHoodPosition(){
        double d = distanceToTarget();
        return 7.49328E-7 * Math.pow(d, 3)
                - (0.000155016 * Math.pow(d, 2))
                + (0.013504 * d)
                - 0.00339345;
    }
    public double getCalculatedRPM(){
        double d = distanceToTarget();
        return 0.00129852*Math.pow(d,3)-0.264266*d*d+26.32123*d+1746.03648;
    }
    public void update(Pose RobotPose){
        if (autoDistancing && distanceToTarget()>40) {
            autoRPM();
            autoHoodPos();
        }
        pose = RobotPose;
    }
}
