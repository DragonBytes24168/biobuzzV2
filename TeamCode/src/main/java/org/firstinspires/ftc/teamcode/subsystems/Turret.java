package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.constants.TurretConstants.kD;
import static org.firstinspires.ftc.teamcode.constants.TurretConstants.kI;
import static org.firstinspires.ftc.teamcode.constants.TurretConstants.kP;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.constants.TurretConstants;

/*
 * HOW TO TUNE (turret on robot, FTC Dashboard/Panels open, graph target vs. actual angle):
 * 1. Set kP, kI, kD, kS to 0.
 * 2. kS: raise motor power slowly by hand. kS = the power where the turret JUST starts moving.
 * 3. kP: step the target between 0 and 90 deg. Raise kP until it gets there fast with a little overshoot.
 * 4. kD: raise until the overshoot/wobble stops.
 * 5. kI: leave at 0. Only add a tiny bit if it always stops slightly short.
 * 6. TOLERANCE_DEG / MAX_SPEED_DEG_PER_S: loosen if atTarget() is never true, tighten if shots miss.
 */
public class Turret {
    DcMotorEx driver;
    double targetAngle;
    PIDFController pidf = new PIDFController(kP, kI, kD,0);
    public static boolean zeroed = false;

    public Turret(HardwareMap hardwareMap){
        this(hardwareMap, true);
    }

    public Turret(HardwareMap hardwareMap, boolean resetEncoder){
        driver = hardwareMap.get(DcMotorEx.class, "driver");
        if (resetEncoder) {
            driver.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            zeroed = true;
        }
        driver.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        driver.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // driver.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public double getAngle(){
        return driver.getCurrentPosition()/TurretConstants.TICKS_PER_TURRET_REV * 360 + TurretConstants.ZERO_OFFSET_DEG;
    }

    public void setTargetAngle(double targetAngle) {
        this.targetAngle = Range.clip(targetAngle, TurretConstants.MIN_ANGLE, TurretConstants.MAX_ANGLE);
    }

    public double getTargetAngle() {
        return targetAngle;
    }
    public void aimAt(Pose pose) {
        setTargetAngle(TurretConstants.AIM_DIRECTION * angleToGoal(pose));
    }

    public double angleToGoal(Pose pose) {
        double dx = TurretConstants.goalX() - pose.x();
        double dy = TurretConstants.goalY() - pose.y();
        double angle = Math.toDegrees(Math.atan2(dy, dx) - pose.heading());
        return AngleUnit.normalizeDegrees(angle);
    }
    public boolean atTarget() {
        double error = Math.abs(targetAngle - getAngle());
        double speed = Math.abs(driver.getVelocity() / TurretConstants.TICKS_PER_MOTOR_REV / TurretConstants.GEAR_RATIO * 360); // deg/s
        return error < TurretConstants.TOLERANCE_DEG && speed < TurretConstants.MAX_SPEED_DEG_PER_S;
    }
    public void update(){
        pidf.setPIDF(kP, kI, kD, 0);
        double error = targetAngle - getAngle();
        double power = pidf.calculate(getAngle(), targetAngle);
        if (Math.abs(error) > TurretConstants.TOLERANCE_DEG) { //whether to add the extra push because of friction
            power += TurretConstants.kS * Math.signum(error);
        }
        driver.setPower(Range.clip(power, -TurretConstants.MAX_POWER, TurretConstants.MAX_POWER));
    }

    public void stop() {
        driver.setPower(0);
    }

}