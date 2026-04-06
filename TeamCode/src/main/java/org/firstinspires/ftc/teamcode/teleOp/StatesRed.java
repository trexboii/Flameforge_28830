package org.firstinspires.ftc.teamcode.teleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.poseStorage;
import org.firstinspires.ftc.teamcode.utilities.AutoAim;

@TeleOp(name="States Red", group="Linear Opmode")
@Configurable
public class StatesRed extends LinearOpMode {
    public static Pose startPose = null;
    public ElapsedTime elapsedTime = new ElapsedTime();
    Robot robot;
    public double intakePower;
    private boolean hasRumbled = false;
    public double targetX = 135;
    public double targetY = 144;
    @Override
    public void runOpMode(){
        if(poseStorage.currentPose != null){
            startPose = poseStorage.currentPose;
            poseStorage.currentPose = null;
        } else{
            startPose = new Pose(21.03797468354438,122.46835443037975,Math.toRadians(136)).mirror();
        }
        robot = new Robot(hardwareMap,startPose,targetX,targetY);
        robot.init();

        waitForStart();
        while(opModeIsActive()){
            double axial   = -gamepad1.left_stick_y; // forward
            double lateral =  gamepad1.left_stick_x; // strafe
            double yaw     =  gamepad1.right_stick_x; // rotate
            robot.drivetrain.drive(axial,lateral,yaw);
            if (!robot.autoShoot.isRunning() && !robot.kicker.isBusy()) {
                if (gamepad2.right_trigger>0){
                    intakePower = (gamepad2.right_trigger);
                }
                else if (gamepad1.left_trigger>0){

                    intakePower=(0.2);
                }
                else if (gamepad2.left_trigger>0) {
                    intakePower = -gamepad2.left_trigger;
                }
                else {
                    intakePower = gamepad1.right_trigger;
                }
            }
            if(!robot.autoShoot.isRunning()) {
                if (!robot.kicker.isBusy()){
                    robot.intake.setIntakePower(intakePower);
                }
                else{
                    robot.intake.setIntakePower(0);
                }
            }
            if (gamepad2.leftBumperWasPressed()){
                robot.autoShoot.startShootingSequence();
            }

            if (gamepad2.dpadDownWasPressed()) {
                robot.turret.toggleAutoAim();
            }
            if(gamepad2.dpadUpWasPressed()){
                robot.shooter.toggleHalfSpeed();
            }
            if (gamepad2.yWasPressed()){
                robot.autoDistance.toggleAutoDistancing();
            }
            robot.turret.setManualInput(gamepad2.right_stick_x);
            if (gamepad2.aWasPressed()){
                robot.autoShoot.off();
                robot.shooter.toggle();
            }
            if (gamepad2.bWasPressed()) {
                robot.hood.incrementUp();
                robot.autoDistance.off();
            }
            if (gamepad2.xWasPressed()) {
                robot.autoDistance.off();
                robot.hood.incrementDown();
            }
            if(gamepad2.dpadRightWasPressed()){
                robot.shooter.setTargetRPM(3600);
                robot.hood.setFarZone();
            }
            if(gamepad2.dpadLeftWasPressed()){
                robot.shooter.setTargetRPM(2800);
                robot.hood.setCloseZone();
            }
            if (gamepad2.rightBumperWasPressed()){
                robot.kicker.kick();
            }
            if (elapsedTime.seconds()>100 && !hasRumbled){
                hasRumbled = true;
                gamepad1.rumble(1,1,1000);
                gamepad2.rumble(1,1,1000);
            }
            robot.addTelemetry(telemetry);
            telemetry.update();
            robot.update();
        }
    }}

