package org.firstinspires.ftc.teamcode.utilities;

import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class AutoAim {
    public static double targetX = 8.8;   // field coords (inches)
    public static double targetY = 144;
    private double filteredTargetTicks=0;
    private enum TurretSide { AIMING, HOLD_FRONT, HOLD_BACK}
    private TurretSide turretSide = TurretSide.AIMING;
    private double DEAD_ZONE_START;
    private double DEAD_ZONE_END;
    private double TICKS_PER_TURRET_ROTATION;
    public double desiredTicks;
    public AutoAim(double start, double end, double ticks, double tx, double ty){
        DEAD_ZONE_START = start;
        DEAD_ZONE_END = end;
        TICKS_PER_TURRET_ROTATION = ticks;
        targetX = tx;
        targetY = ty;
    }
    public boolean isEndCloser(){
        return endIsCloser(desiredTicks);
    }

    public double getTargetTicks(Pose robotPose) {
        // Compute target relative to robot
        double dx = targetX - robotPose.getX();
        double dy = targetY - robotPose.getY();
        double fieldAngle = Math.atan2(dy, dx);

        // Convert to robot-relative turret angle (CW positive)
        double desiredRad = -(fieldAngle - robotPose.getHeading());
        desiredTicks = desiredRad / (2.0 * Math.PI) * TICKS_PER_TURRET_ROTATION;
        //determine what to do
        if (isInDeadZone(desiredTicks)) {
            if (endIsCloser(desiredTicks)) {
                filteredTargetTicks = normalize(DEAD_ZONE_END);
            } else {
                filteredTargetTicks = normalize(DEAD_ZONE_START);
            }
        } else {
            filteredTargetTicks = normalize(desiredTicks);
        }

        return filteredTargetTicks;
    }
    // Normalize ticks to [DEAD_ZONE_START,DEAD_ZONE_END]
    //Which is pretty much 0-260 but we have to trick it and say 400-700
    public double normalize(double ticks) {
        while (ticks < 0){
            ticks += TICKS_PER_TURRET_ROTATION;
        }
        while (ticks >= TICKS_PER_TURRET_ROTATION){
            ticks -= TICKS_PER_TURRET_ROTATION;
        }
        return ticks;
    }
        private boolean isInDeadZone(double ticks) {
            double norm = normalize(ticks);

            return norm >= DEAD_ZONE_START && norm <= DEAD_ZONE_END;
        }

        // Determine what edge to clamp to
        public boolean endIsCloser(double ticks){
            return Math.abs(normalize(ticks)-DEAD_ZONE_START) <
                    Math.abs(normalize(ticks)-DEAD_ZONE_END);
        }


}
