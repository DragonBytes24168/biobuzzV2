package org.firstinspires.ftc.teamcode.testingopmode;

import android.graphics.Color;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "color sensor for pollen", group = "Test")
public class colorSensingPollen extends LinearOpMode {
    @Override
    public void runOpMode() {
        NormalizedColorSensor sensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
        float gain = 2;
        float[] hsv = new float[3];

        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.dpad_up) gain += 0.05;
            if (gamepad1.dpad_down && gain > 1) gain -= 0.05;
            sensor.setGain(gain);

            NormalizedRGBA c = sensor.getNormalizedColors();
            Color.colorToHSV(c.toColor(), hsv);

            telemetry.addData("Gain", "%.2f", gain); // adjust until value is around 0.5 *write this down
            telemetry.addData("Hue", "%.1f", hsv[0]); // write lowest and highest hue
            telemetry.addData("Saturation", "%.3f", hsv[1]); //write this down
            telemetry.addData("Value", "%.3f", hsv[2]); //write this down
            if (sensor instanceof DistanceSensor) {
                telemetry.addData("Distance (cm)", "%.2f", //write this down
                        ((DistanceSensor) sensor).getDistance(DistanceUnit.CM));
            }
            telemetry.update();
        }
    }
}