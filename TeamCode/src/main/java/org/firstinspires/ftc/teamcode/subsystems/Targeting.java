package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;

public class Targeting {
    double maxShift = 0; //TODO: try, then adjust when needed
    public Targeting(){
    }

    public Pose getCenter(){
        double x = ConditionSaver.isRed ? 59.25 : 84.75;
        double y = ConditionSaver.farHiveUp ? 88 : 56;
        return new Pose(x, y, 0);
    }
    public Pose getDynamicTarget(Pose robot){
        Pose center = getCenter();
        double side = Math.abs(robot.x() - center.x());
        double forward = Math.abs(robot.y() - center.y());
        double sideAngle = Math.toDegrees(Math.atan2(side, forward));

        double shift = 0;
        if (sideAngle >= 30) {
            shift = maxShift * Math.signum(robot.x() - center.x());
        }
        return new Pose(center.x() + shift, center.y(), 0);
    }
}
