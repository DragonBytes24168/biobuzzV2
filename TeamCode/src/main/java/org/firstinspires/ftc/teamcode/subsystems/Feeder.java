package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;

public class Feeder {

    private final double power;

    private CRServo continuousServo;

    /** Finds the configured feeder servo, validates its power setting, and initializes it stopped. */
    public Feeder(HardwareMap hardwareMap) {
        power = ShooterConstants.feederPower;
        if (!Double.isFinite(power) || Math.abs(power) > 1) {
            throw new IllegalArgumentException("Feeder power must be between -1 and 1");
        }
        try {
            continuousServo = hardwareMap.get(CRServo.class, ShooterConstants.feederName);
            continuousServo.setPower(0);
        } catch (RuntimeException e) {
            continuousServo = null;
        }
    }

    /** Runs the feeder at its configured power when true; sets its power to zero when false. */
    public void roll(boolean pressed) {
        if (continuousServo == null) return;
        continuousServo.setPower(pressed ? power : 0);
    }

    public void reverse() {
        if (continuousServo == null) return;
        continuousServo.setPower(-power);
    }

    /** Sets feeder power to zero to stop feeding balls. */
    public void stop() {
        if (continuousServo == null) return;
        continuousServo.setPower(0);
    }
}