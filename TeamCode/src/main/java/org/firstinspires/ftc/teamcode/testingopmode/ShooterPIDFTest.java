package org.firstinspires.ftc.teamcode.testingopmode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.ShooterVelocityController;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;

/** Dashboard ShooterConstants targets are live; hardware settings require re-init. */
@TeleOp(name = "Two Motor Roller PIDF Test", group = "Test")
public class ShooterPIDFTest extends OpMode {
    private ShooterVelocityController shooter;
    private boolean a,x,y,up,down;
    private String feederFault = "";
    /** Initializes the PIDF test and optional feeder, then displays controls and any setup faults. */
    @Override public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        shooter = new ShooterVelocityController(hardwareMap);
        // Motor-only mode does not even require a configured feeder.
        if (ShooterConstants.feedingEnabled) {
            try { shooter.attachFeeder(new Feeder(hardwareMap)); }
            catch (RuntimeException e) { feederFault = e.getMessage(); }
        }
        telemetry.addLine("A start; B stop; X request pulse; Y apply PIDF overrides");
        telemetry.addLine("D-pad up/down: roller +/-50 RPM");
        telemetry.addLine("Feed disabled by default. Re-init after hardware/feed-enable changes.");
        telemetry.addData("Optional feeder fault", feederFault);
        shooter.addTelemetry(telemetry);
    }
    /** Reads test buttons and live RPM changes, updates the controller, and reports telemetry; B stops even if other buttons are pressed. */
    @Override public void loop() {
        if (gamepad1.dpad_up && !up) ShooterConstants.targetRollerRPM += 50;
        if (gamepad1.dpad_down && !down) ShooterConstants.targetRollerRPM = Math.max(0,ShooterConstants.targetRollerRPM-50);
        shooter.setRollerRPM(ShooterConstants.targetRollerRPM);
        if (gamepad1.y && !y) shooter.applyPIDF();
        if (gamepad1.a && !a) shooter.setLauncher(true);
        if (gamepad1.x && !x) shooter.requestShot();
        if (gamepad1.b) shooter.stop(); // Stop wins over simultaneous start/shot.
        shooter.update();
        telemetry.addData("Optional feeder fault", feederFault);
        shooter.addTelemetry(telemetry);
        a=gamepad1.a; x=gamepad1.x; y=gamepad1.y;
        up=gamepad1.dpad_up; down=gamepad1.dpad_down;
        telemetry.addData("target", shooter.getTargetVelocity());
        telemetry.addData("actual1", shooter.getMotorVelocity());
        telemetry.addData("actual2", shooter.getSecondMotorVelocity());
        telemetry.update();
    }
    /** Stops the shooter and attached feeder when the test OpMode ends. */
    @Override public void stop() { if (shooter != null) shooter.stop(); }
}
