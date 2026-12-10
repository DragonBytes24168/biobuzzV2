package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Color;

import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;

public class Intake {

    private static final double INTAKE_POWER = 0.90;
    private final float[] hsv = new float[3];

    private final DcMotorEx motor;
   // private final NormalizedColorSensor colorSensor;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(
                DcMotorEx.class,
                "intake"
        );

  //      colorSensor = hardwareMap.get(NormalizedColorSensor.class, "sensor_color");

        motor.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        motor.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        motor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        motor.setPower(0);

    }

/**    public boolean isYellow() {
        NormalizedRGBA c = colorSensor.getNormalizedColors();
        Color.colorToHSV(c.toColor(), hsv);
        double hue = hsv[0];
        double sat = hsv[1];
        double dist = ((DistanceSensor) colorSensor).getDistance(DistanceUnit.CM);

        return dist < RobotConstants.BALL_DIST
                && sat > RobotConstants.SAT
                && hue > RobotConstants.HUE_MIN
                && hue < RobotConstants.HUE_MAX;
    } **/

    public void setOn(boolean on) {
    //    boolean robotFull = isYellow();
        if (on /*&& !robotFull*/){
            motor.setPower(INTAKE_POWER);
        }else{
            motor.setPower(0);
        }
    }

    public void stop() {
        motor.setPower(0);
    }
}