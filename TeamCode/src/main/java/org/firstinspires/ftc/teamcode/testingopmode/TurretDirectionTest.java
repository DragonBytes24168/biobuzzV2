package org.firstinspires.ftc.teamcode.testingopmode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.constants.TurretConstants;

/*
 * TURRET DIRECTION + kS TEST (no PID, raw power only)
 *
 * Point the turret straight forward BEFORE pressing INIT (encoder resets to 0 at init).
 *
 * STEP 1 - Direction:
 *   Push the right stick right a little. "Angle" should go UP (positive).
 *   If it goes DOWN, un-comment the setDirection(REVERSE) line in Turret.java
 *   AND in this file, then test again.
 *
 * STEP 2 - kS (friction push):
 *   Let go of the stick. Tap dpad up to add +0.01 power at a time.
 *   The FIRST power where the turret starts turning by itself = kS.
 *   Do the same with dpad down (negative). Use the bigger of the two numbers.
 *   Press B to reset the step power to 0.
 *
 * SAFETY: power is capped at STICK_MAX_POWER, and it cuts power if the turret
 * goes past MIN_ANGLE / MAX_ANGLE (only works once direction is correct!).
 */
@Config
@TeleOp(name = "Turret Direction Test", group = "Test")
public class TurretDirectionTest extends OpMode {

    public static double STICK_MAX_POWER = 0.3; // max power the stick can give
    public static double STEP = 0.01;           // how much dpad changes power

    private DcMotorEx driver;
    private double stepPower = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        driver = hardwareMap.get(DcMotorEx.class, "driver");
        driver.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        driver.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        driver.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // driver.setDirection(DcMotorSimple.Direction.REVERSE); // keep the same as Turret.java

        telemetry.addLine("Turret should be facing FORWARD now. Press PLAY.");
        telemetry.update();
    }

    @Override
    public void loop() {
        // dpad = slow step power for finding kS, B = reset
        if (gamepad1.dpadUpWasPressed())   stepPower += STEP;
        if (gamepad1.dpadDownWasPressed()) stepPower -= STEP;
        if (gamepad1.bWasPressed())        stepPower = 0;

        // stick overrides the step power when you move it
        double stick = gamepad1.right_stick_x;
        double power;
        if (Math.abs(stick) > 0.05) {
            power = stick * STICK_MAX_POWER;
        } else {
            power = stepPower;
        }
        power = Range.clip(power, -STICK_MAX_POWER, STICK_MAX_POWER);

        double ticks = driver.getCurrentPosition();
        double angle = ticks / TurretConstants.TICKS_PER_TURRET_REV * 360 + TurretConstants.ZERO_OFFSET_DEG;

        // soft limits: don't push further past the edges
        boolean atLimit = false;
        if (angle > TurretConstants.MAX_ANGLE && power > 0) { power = 0; atLimit = true; }
        if (angle < TurretConstants.MIN_ANGLE && power < 0) { power = 0; atLimit = true; }

        driver.setPower(power);

        double degPerSec = driver.getVelocity() / TurretConstants.TICKS_PER_TURRET_REV * 360;

        telemetry.addData("Power", "%.3f", power);
        telemetry.addData("Step power (dpad)", "%.3f", stepPower);
        telemetry.addData("Ticks", "%.0f", ticks);
        telemetry.addData("Angle (deg)", "%.1f", angle);
        telemetry.addData("Speed (deg/s)", "%.1f", degPerSec);
        if (atLimit) telemetry.addLine("!! AT SOFT LIMIT - power cut !!");
        telemetry.addLine("Stick right -> angle should go UP");
        telemetry.addLine("dpad up/down = +/- step, B = step to 0");
        telemetry.update();
    }

    @Override
    public void stop() {
        driver.setPower(0);
    }
}
