package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.Deadline;
import org.firstinspires.ftc.teamcode.utilities.AutoAim;
@Configurable
public class Turret {
    private DcMotor turret;
    private boolean autoAiming = false;
    private ElapsedTime PIDTimer = new ElapsedTime();
    public static double kP = 0.005;
    public static double kD = 0.0001;
    public static double kF = 0.075;
    public double lastError = 0;
    private double targetTicks;
    public AutoAim autoAim;
    private double manual = 0;
    public final int DEAD_ZONE_START = 400;
    public final int DEAD_ZONE_END = 700;
    public final double TURRET_TEETH = 110.0;
    public final double TURRET_PINION_TEETH = 22.0;
    public final int TURRET_GEAR_RATIO = 5;
    public final int TICKS_PER_MOTOR_ROTATION = 28;
    public double targetX;
    public double targetY;
    // computed
    public final double TICKS_PER_TURRET_ROTATION =
            TICKS_PER_MOTOR_ROTATION * TURRET_GEAR_RATIO * (TURRET_TEETH / TURRET_PINION_TEETH);
    public final int TURRET_LIMIT = (int)(TICKS_PER_TURRET_ROTATION / 2.0);
    public Turret(HardwareMap hardwareMap, double tx, double ty){
        turret = hardwareMap.get(DcMotor.class,"turret");
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        targetX = tx;
        targetY = ty;
        autoAim = new AutoAim(DEAD_ZONE_START,DEAD_ZONE_END,
                TICKS_PER_TURRET_ROTATION, tx, ty);
    }
    public double getTurretPosition(){
        return turret.getCurrentPosition();
    }
    public void toggleAutoAim(){
        autoAiming = !autoAiming;
    }
    public void turnOffAutoAim(){ if(autoAiming){autoAiming=false;}}
    public boolean getAutoAim(){return autoAiming;}
    public double getPower(){return turret.getPower();};
    public double getDesiredTicks(){return targetTicks;};
    public void setManualInput(double power){
        manual = power;
    }
    private void calculateAndSetMotorPower(double targetTicks, double currentTicks){

        double error = targetTicks-currentTicks;

        // Error deadband
        if (Math.abs(error) < 5) {
            turret.setPower(0);
            lastError = error;
            PIDTimer.reset();
            return;
        }

        double power = kP * error;

        // static friction compensation
        power += Math.signum(power) * kF;
        //derivative
        power += (error-lastError)/(PIDTimer.seconds()) * kD;

        power = Math.max(-0.6, Math.min(0.6, power));

        turret.setPower(power);

        lastError = error;
        PIDTimer.reset();
    }
    private void manualUpdate(double power){
        if (Math.abs(manual) > 0.05) {
            double current = getTurretPosition();
            boolean atBackLimit  = current <= 0;
            boolean atFrontLimit = current >=  DEAD_ZONE_START;

            boolean pushingFurtherBack  = atBackLimit  && manual < 0;
            boolean pushingFurtherFront = atFrontLimit && manual > 0;

            if (pushingFurtherBack || pushingFurtherFront) {
                turret.setPower(0);
            } else {
                turret.setPower(0.7 * manual);
            }

        } else {
            turret.setPower(0);
        }

    }
    public void update(Pose pose){
        if (autoAiming && Math.abs(manual)<0.1) {
            targetTicks = autoAim.getTargetTicks(pose);
            calculateAndSetMotorPower(targetTicks, getTurretPosition());
        }
        else {
            manualUpdate(manual);
            turnOffAutoAim();
        }
    }
    }


