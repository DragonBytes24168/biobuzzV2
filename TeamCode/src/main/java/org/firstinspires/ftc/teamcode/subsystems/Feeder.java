package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;

public class Feeder {

    private final double power;

    private final CRServo continuousServo;

    public Feeder(HardwareMap hardwareMap) {
        power = ShooterConstants.feederPower;
        if (!Double.isFinite(power) || Math.abs(power) > 1) {
            throw new IllegalArgumentException("Feeder power must be between -1 and 1");
        }
        continuousServo = hardwareMap.get(
                CRServo.class,
                ShooterConstants.feederName
        );

        continuousServo.setPower(0);
    }

    public void roll(boolean pressed) {
        continuousServo.setPower(
                pressed ? power : 0
        );
    }

    public void stop() {
        continuousServo.setPower(0);
    }
}