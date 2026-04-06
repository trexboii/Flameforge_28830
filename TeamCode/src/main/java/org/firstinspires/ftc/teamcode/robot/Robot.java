package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Hood;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Kicker;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.utilities.AutoDistance;
import org.firstinspires.ftc.teamcode.utilities.ThreeBallShoot;

public class Robot {
    //Subsystems
    public Shooter shooter;
    public Intake intake;
    public Kicker kicker;
    public Hood hood;
    public Turret turret;
    public Drivetrain drivetrain;
    public Follower follower;
    public ThreeBallShoot autoShoot;
    public AutoDistance autoDistance;
    private double d;

    public Robot(HardwareMap hardwareMap, Pose startPose, double targetX, double targetY){
        this.follower = Constants.createFollower(hardwareMap);
        follower.setPose(startPose);
        this.shooter = new Shooter(hardwareMap);
        this.intake = new Intake(hardwareMap);
        this.hood = new Hood(hardwareMap);
        this.kicker = new Kicker(hardwareMap);
        this.turret = new Turret(hardwareMap, targetX, targetY);
        this.drivetrain = new Drivetrain(hardwareMap);
        this.autoShoot = new ThreeBallShoot(intake,hood,kicker,turret,shooter);
        this.autoDistance = new AutoDistance(shooter,hood, follower.getPose(),targetX,targetY);
    }
    public void init(){
        hood.init();
    }
    public void addTelemetry(Telemetry telemetry){
        telemetry.addData("Actual RPM",shooter.getCurrentRPM());
        telemetry.addData("Target RPM", shooter.getTargetRPM());
        telemetry.addData("Shooter Power",shooter.getPower());
        telemetry.addData("turret actual ticks",turret.getTurretPosition());
        telemetry.addData("turret desired ticks",turret.getDesiredTicks());
        telemetry.addData("turretNorm", turret.autoAim.normalize(turret.getTurretPosition()));
        telemetry.addData("Turret Power", turret.getPower());
        telemetry.addData("end is closer",turret.autoAim.isEndCloser());
        telemetry.addData("pose", "%.1f, %.1f, %.2f", (follower.getPose().getX()), follower.getPose().getY(), follower.getPose().getHeading());
        telemetry.addData("distance to goal", autoDistance.distanceToTarget());
        telemetry.addData("calculated rpm",autoDistance.getCalculatedRPM());
        telemetry.addData("calculated hood pos",autoDistance.getCalculatedHoodPosition());
        telemetry.addData("autoshoot is running",autoShoot.isRunning());
        telemetry.addData("intake power", intake.getIntakePower());
        telemetry.addData("hood position",hood.getHoodPosition());
    }

    public void update(){
        follower.update();
        shooter.update();
        intake.update();
        hood.update();
        kicker.update();
        autoDistance.update(follower.getPose());
        autoShoot.update();
        turret.update(follower.getPose());
        drivetrain.update();
    }
}

