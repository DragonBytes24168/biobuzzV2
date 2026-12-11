package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Paths;

/** Synthetic encoder inputs exercise production control logic, not hub firmware or ball physics. */
public class ShooterScenarios {
    private static PrintWriter trace;
    private static int passed;

    private static void check(boolean condition, String message) {
        if (!condition) throw new AssertionError(message);
    }

    private static class Rig {
        final String name;
        final DcMotorEx top = new DcMotorEx(), bottom = new DcMotorEx();
        final CRServo feeder = new CRServo();
        final ShooterVelocityController controller;
        double time, feedStarted;
        boolean wasFeeding;
        int pulses;

        Rig(String name) {
            this.name = name;
            ShooterConstants.motorName = "launchTop";
            ShooterConstants.secondMotorName = "launchBottom";
            ShooterConstants.hardwareConfirmed = true;
            ShooterConstants.ticksPerMotorRevolution = 28; // TEST FIXTURE ONLY, still unconfirmed on robot.
            ShooterConstants.rollerRevolutionsPerMotorRevolution = 1;
            ShooterConstants.maxMotorRPM = 5000;
            ShooterConstants.maxRollerRPM = 5000;
            ShooterConstants.targetRollerRPM = 4000; // Synthetic test target, not a recommendation.
            ShooterConstants.overridePIDF = false;
            ShooterConstants.toleranceFraction = 0.05;
            ShooterConstants.stabilizationMs = 200;
            ShooterConstants.spinupTimeoutMs = 10000;
            ShooterConstants.recoveryTimeoutMs = 3000;
            ShooterConstants.feedingEnabled = true;
            ShooterConstants.feederName = "feeder";
            ShooterConstants.feederPower = -0.9;
            ShooterConstants.feedPulseMs = 150;
            ShooterConstants.feedTimeoutMs = 500;
            HardwareMap map = new HardwareMap();
            map.devices.put("launchTop", top);
            map.devices.put("launchBottom", bottom);
            map.devices.put("feeder", feeder);
            controller = new ShooterVelocityController(map, () -> time);
            controller.attachFeeder(new Feeder(map));
            controller.setLauncher(true);
            controller.update();
            check(controller.getFault().isEmpty(), "Fixture initialization failed");
        }

        // First-order speed response is an illustrative encoder-input generator.
        // It does not model PIDF coefficients, voltage/current, shared-shaft torque or belt mechanics.
        void tick(double dt, double tau, double ceilingFraction, boolean simulateBallLoad) {
            double alpha = 1 - Math.exp(-dt / tau);
            top.velocity += (top.target * ceilingFraction - top.velocity) * alpha;
            bottom.velocity += (bottom.target * ceilingFraction - bottom.velocity) * alpha;
            if (simulateBallLoad && feeder.power != 0 && time - feedStarted >= 40) {
                top.velocity *= 0.70;
                bottom.velocity *= 0.70;
            }
            time += dt;
            controller.update();
            record();
        }

        void record() {
            boolean feeding = feeder.power != 0;
            if (feeding && !wasFeeding) { pulses++; feedStarted = time; }
            if (feeding && !wasFeeding) check(controller.getState() == ShooterVelocityController.State.FEEDING, "Feed/state mismatch");
            if (controller.getState() == ShooterVelocityController.State.STOPPED) {
                check(top.target == 0 && bottom.target == 0 && !feeding, "Stopped output remains active");
            }
            wasFeeding = feeding;
            trace.printf(java.util.Locale.US, "%s,%.0f,%.0f,%.1f,%.1f,%s,%.2f,%.1f,%s%n",
                    name, time, controller.getTargetRollerRPM(), controller.getActualMotorRPM(),
                    controller.getSecondMotorRPM(), controller.getState(), feeder.power,
                    controller.getRecoveryMs(), controller.getFault());
        }

        void ready() {
            for (int n = 0; n < 500 && !controller.isReady(); n++) tick(20, 250, 1, false);
            check(controller.isReady(), name + " did not become ready");
        }
        void feed() {
            ready();
            check(controller.requestShot(), "Could not request pulse");
            controller.update(); record();
            check(feeder.power != 0, "Ready shot did not feed");
        }
        void stopped() {
            check(top.target == 0 && bottom.target == 0 && feeder.power == 0, "Outputs not stopped");
        }
    }

    private static void pass(String name, String detail) {
        passed++;
        System.out.println("PASS | " + name + " | " + detail);
    }

    public static void main(String[] args) throws Exception {
        Files.createDirectories(Paths.get(args[0]));
        try (PrintWriter writer = new PrintWriter(Files.newBufferedWriter(Paths.get(args[0], "shooter-trace.csv")))) {
            trace = writer;
            trace.println("scenario,time_ms,target_roller_rpm,motor1_rpm,motor2_rpm,state,feed_power,recovery_ms,fault");
            Rig r = new Rig("queued_spinup");
            check(r.controller.requestShot(), "Spinup should accept one pending request");
            check(!r.controller.requestShot(), "Second pending request accepted");
            for (int n = 0; n < 200 && r.pulses == 0; n++) r.tick(20, 250, 1, false);
            check(r.pulses == 1 && r.time >= 200, "Queued feed did not wait for speed/hold");
            r.controller.stop(); r.stopped();
            pass(r.name, "One request waits for speed stabilization; duplicate rejected");

            r = new Rig("repeated_pulses_120s");
            for (int n = 0; n < 6000; n++) {
                boolean accepted = r.controller.requestShot();
                if (r.controller.getState() == ShooterVelocityController.State.FEEDING
                        || r.controller.getState() == ShooterVelocityController.State.RECOVERING) {
                    check(!accepted, "Overlapping feed accepted");
                }
                r.tick(20, 250, 1, true);
                check(r.controller.getFault().isEmpty(), "Unexpected fault in repeat sequence");
            }
            check(r.pulses >= 10, "Repeat sequence failed to exercise enough recoveries");
            r.controller.stop(); r.stopped();
            pass(r.name, r.pulses + " simulated feed pulses with imposed speed drops; NOT scored balls or predicted throughput");

            r = new Rig("unattainable_speed");
            r.controller.requestShot();
            for (int n = 0; n < 501; n++) r.tick(20, 350, 0.8, false);
            check(!r.controller.getFault().isEmpty() && r.pulses == 0, "Unattainable target did not time out");
            r.stopped(); pass(r.name, "80% attainable encoder speed: no feed, spinup timeout stops motors");

            r = new Rig("jam_after_feed"); r.feed();
            for (int n = 0; n < 152; n++) {
                r.top.velocity = 0; r.bottom.velocity = 0; r.time += 20;
                r.controller.update(); r.record();
            }
            check(!r.controller.getFault().isEmpty(), "Persistent stall did not fault");
            r.stopped(); pass(r.name, "Persistent zero speed stops feed, then recovery timeout latches fault");

            r = new Rig("one_encoder_zero"); r.ready();
            r.bottom.velocity = 0; r.time += 20; r.controller.update(); r.record();
            check(!r.controller.isReady() && !r.controller.requestShot(), "One good encoder hid a failure");
            r.controller.stop(); r.stopped(); pass(r.name, "One stopped encoder blocks readiness");

            r = new Rig("encoder_sign_reversed"); r.ready();
            r.bottom.velocity = -r.bottom.target; r.time += 20; r.controller.update(); r.record();
            check(!r.controller.isReady(), "Negative encoder speed accepted");
            r.controller.stop(); r.stopped(); pass(r.name, "Wrong-sign feedback blocks readiness");

            r = new Rig("encoder_nan"); r.feed();
            r.top.velocity = Double.NaN; r.time += 20; r.controller.update(); r.record();
            check(!r.controller.isReady() && r.feeder.power == 0, "Nonfinite measurement allowed feeding");
            r.controller.stop(); r.stopped(); pass(r.name, "Invalid measurement stops active feeding");

            r = new Rig("stop_during_feed"); r.feed();
            r.controller.stop(); r.record(); r.stopped();
            check(!r.controller.requestShot(), "Shot accepted after stop");
            pass(r.name, "Stop zeros both motor commands and feeder immediately");

            r = new Rig("target_change_during_feed"); r.feed();
            r.controller.setRollerRPM(3500); r.record();
            check(r.feeder.power == 0 && !r.controller.isReady(), "Target change failed to cancel feed/readiness");
            r.ready(); check(r.pulses == 1, "Canceled shot resumed without a new request");
            r.controller.stop(); r.stopped(); pass(r.name, "Target change cancels pulse and re-stabilizes");

            r = new Rig("disable_feeding"); r.feed();
            ShooterConstants.feedingEnabled = false; r.time += 20; r.controller.update(); r.record();
            check(r.feeder.power == 0 && !r.controller.requestShot(), "Feed disable ignored");
            r.controller.stop(); r.stopped(); pass(r.name, "Disable stops feeding on next update");

            r = new Rig("control_loop_gap"); r.feed();
            r.time += 600; r.controller.update(); r.record();
            check(r.controller.getFault().contains("Feed timeout"), "Watchdog missed loop gap");
            r.stopped(); pass(r.name, "600 ms gap faults when execution resumes; cannot stop outputs during the gap");

            r = new Rig("noisy_readiness");
            for (int n = 0; n < 100; n++) {
                r.top.velocity = r.top.target; r.bottom.velocity = r.bottom.target * (n % 2 == 0 ? 0.94 : 1.0);
                r.time += 20; r.controller.update(); r.record();
                check(!r.controller.isReady(), "Intermittent tolerance samples incorrectly accumulated");
            }
            r.controller.stop(); r.stopped(); pass(r.name, "Alternating good/bad samples cannot satisfy continuous hold");

            r = new Rig("belt_slip_unobservable"); r.ready();
            // Actual shaft speed could be lower while both motor encoders remain at target.
            // There is no shaft sensor in this API: the controller receives identical inputs.
            r.top.velocity = r.top.target; r.bottom.velocity = r.bottom.target;
            r.time += 20; r.controller.update(); r.record();
            check(r.controller.isReady(), "Unexpected sensor information in fixture");
            r.controller.stop(); r.stopped();
            pass(r.name, "LIMITATION confirmed: encoder-only controller cannot detect common belt slip");
        }
        System.out.println("TOTAL: " + passed + " scenarios passed. Synthetic inputs only; no ball flight, field scoring, turret motion or drivetrain physics validated.");
    }
}
