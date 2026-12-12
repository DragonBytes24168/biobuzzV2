package org.firstinspires.ftc.teamcode.testingopmode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.constants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/*
 * TURRET PID TUNE (run Turret Direction Test FIRST so direction + kS are right)
 *
 * Point the turret straight forward BEFORE pressing INIT.
 * Open FTC Dashboard (192.168.43.1:8080/dash), open the Graph view and pick
 * "Target" and "Angle". Edit kP / kD / kS / TEST_TARGET under TurretConstants.
 *
 * Buttons:
 *   A = flip TEST_TARGET between 0 and STEP_SIZE (45 deg) -> watch the graph
 *   X = turn the turret OFF (safety), Y = turn it back ON
 *
 * Tuning order (same as the notes in Turret.java):
 *   kS from the direction test -> raise kP until fast with a little overshoot
 *   -> raise kD until the wobble stops -> leave kI at 0.
 */
@Config
@TeleOp(name = "Turret PID Tune", group = "Test")
public class TurretPIDTune extends OpMode {

    public static double STEP_SIZE = 45; // degrees A flips to

    private Turret turret;
    private DcMotorEx driver; // same motor as inside Turret, only used to READ power
    private boolean enabled = true;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        turret = new Turret(hardwareMap); // resets the encoder: turret must face forward
        driver = hardwareMap.get(DcMotorEx.class, "driver");
        TurretConstants.TEST_TARGET = 0;

        telemetry.addLine("Turret should be facing FORWARD now. Press PLAY.");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) {
            TurretConstants.TEST_TARGET = (TurretConstants.TEST_TARGET == 0) ? STEP_SIZE : 0;
        }
        if (gamepad1.xWasPressed()) enabled = false;
        if (gamepad1.yWasPressed()) enabled = true;

        turret.setTargetAngle(TurretConstants.TEST_TARGET);

        if (enabled) {
            turret.update();
        } else {
            driver.setPower(0);
        }

        double target = turret.getTargetAngle(); // after clipping to MIN/MAX
        double angle = turret.getAngle();

        // these names show up as lines you can graph in Dashboard
        telemetry.addData("Target", target);
        telemetry.addData("Angle", angle);
        telemetry.addData("Error", target - angle);
        telemetry.addData("Power", driver.getPower());
        telemetry.addData("At target", turret.atTarget());
        telemetry.addData("Enabled", enabled);
        telemetry.addData("kP / kD / kS", "%.4f / %.4f / %.3f",
                TurretConstants.kP, TurretConstants.kD, TurretConstants.kS);
        telemetry.addLine("A = flip 0/" + STEP_SIZE + ", X = off, Y = on");
        telemetry.update();
    }

    @Override
    public void stop() {
        driver.setPower(0);
    }
}
