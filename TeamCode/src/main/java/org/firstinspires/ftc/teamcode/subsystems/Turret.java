package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.seattlesolvers.solverslib.controller.PIDFController;

@Config
public class Turret {
    public DcMotorEx turret;
    double power = 0.5;
    double ticksPerMotorRev = 537.7;
    double gearRatio = 4;
    double ticksPerTurretRev  = ticksPerMotorRev * gearRatio;
    double maxAngle;
    double minAngle;
    double fieldAngleRad;
    double target = 30;
    public static double kD = 0.001;
    public static double kP = 0.036;
    public static double kS = 0.08;

    PIDFController pidf;
    public Turret(HardwareMap hardwareMap){
        turret = hardwareMap.get(DcMotorEx.class, "driver");
        maxAngle = 130;
        minAngle = -130;
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        //TODO: find the pidf coefficients with tuning

        pidf = new PIDFController(kP, 0, kD, 0);

    }

    public void manual(boolean manualOn, double joystick){
        power = 0.5;
        boolean pastMax = getAngle() > maxAngle && joystick > 0;
        boolean pastMin = getAngle() < minAngle && joystick < 0;
        if (manualOn && !pastMax && !pastMin)
            turret.setPower(power * joystick);
        else turret.setPower(0);
    }

    public double getAngle(){
        int ticks = turret.getCurrentPosition();
        return ticks / ticksPerTurretRev * 360;
    }

    public void goTo(double angle){
        target = Range.clip(angle, minAngle, maxAngle);
        pidf.setPIDF(kP, 0, kD, 0);
        power = pidf.calculate(getAngle(), target);
        if (Math.abs(target - getAngle()) > 1) {
            power += kS * Math.signum(target - getAngle());
        }
        turret.setPower(Range.clip(power, -0.3, 0.3));
    }

    public void autoaim(Pose robot, double targetX, double targetY){
        fieldAngleRad = Math.atan2(targetY-robot.y(), targetX-robot.x());
        goTo(AngleUnit.normalizeDegrees(Math.toDegrees(fieldAngleRad - robot.heading())));
    }

}
