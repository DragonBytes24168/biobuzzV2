package org.firstinspires.ftc.teamcode.opmode.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.ShooterVelocityController;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp(name = "Main TeleOp")
public class MainTeleOp extends OpMode {

    private Follower follower;
    private Intake intake;
    private Turret turret;
    private Launcher launcher;
    private Gate gate;
    private ShooterVelocityController pidfLauncher;
    private boolean usePidf;

    private boolean autoAim = true;
    private boolean yLast = false;

    /** Initializes intake and turret and selects either the original launcher or PIDF once for this run. */
    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
       // follower = Constants.create(hardwareMap);
        //follower.setPose(new Pose(72, 72, 0));
        intake = new Intake(hardwareMap);
        turret = new Turret(hardwareMap);
     //   gate = new Gate(hardwareMap);
     //   gate.setGate(true);
        // Choose once at init so two controllers never own the same motors.
        usePidf = ShooterConstants.usePidfInMainTeleOp;
        if (usePidf) pidfLauncher = new ShooterVelocityController(hardwareMap);
        else launcher = new Launcher(hardwareMap);
    }


    /** Handles intake and launcher bumpers and displays status; the existing drive and turret movement blocks remain commented out. */
    @Override
    public void loop() {
     /**   follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x);
        follower.update(); **/

        if (usePidf && gamepad1.aWasPressed()) pidfLauncher.applyPIDF();


        intake.setOn(gamepad1.right_bumper);
        if (usePidf) {
            pidfLauncher.setLauncher(gamepad1.left_bumper);
            pidfLauncher.update();
            pidfLauncher.addTelemetry(telemetry);
            telemetry.addData("target", pidfLauncher.getTargetVelocity());
            telemetry.addData("actual1", pidfLauncher.getMotorVelocity());
            telemetry.addData("actual2", pidfLauncher.getSecondMotorVelocity());
        } else {
            launcher.setLauncher(gamepad1.left_bumper);
        }
        telemetry.addData("Launcher mode", usePidf ? "Velocity PIDF" : "Original power control");

        if (gamepad1.y && !yLast) autoAim = !autoAim;
        yLast = gamepad1.y;

        boolean wantShot = gamepad1.right_trigger > 0.5;
        boolean ready = usePidf ? pidfLauncher.isReady() : gamepad1.left_bumper;
      //  gate.setGate(!(wantShot && ready));
     //   telemetry.addData("Gate", (wantShot && ready) ? "OPEN" : "closed");

   /**     if (autoAim) {
            turret.aimAt(follower.pose());
        } else if (gamepad1.dpad_left) {
            turret.setTargetAngle(turret.getTargetAngle() + 2);
        } else if (gamepad1.dpad_right) {
            turret.setTargetAngle(turret.getTargetAngle() - 2);
        }
        turret.update(); **/

     //   Pose p = follower.pose();
      //  telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Turret", "%.1f -> %.1f", turret.getAngle(), turret.getTargetAngle());
        telemetry.addData("Auto aim", autoAim);
        telemetry.addData("On target", turret.atTarget());
     //   telemetry.addData("Yellow", intake.isYellow());
        telemetry.update();
    }
    /** Stops the intake and selected launcher when TeleOp ends, still attempting the launcher if the intake stop fails. */
    @Override
    public void stop() {
        // Stop the selected launcher even if an intake hardware call fails.
        try {
            if (intake != null) intake.stop();
        } finally {
            if (pidfLauncher != null) pidfLauncher.stop();
            if (launcher != null) launcher.stop();
        }
    }
}
