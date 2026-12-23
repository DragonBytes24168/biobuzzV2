package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import java.util.function.DoubleSupplier;

/** Two motor hub velocity PIDF loops driving one shared roller shaft. Public targets are roller RPM. */
public class ShooterVelocityController {
    public enum State { STOPPED, SPINNING_UP, READY, FEEDING, RECOVERING }
    private final DoubleSupplier clockMs;
    private DcMotorEx motor, secondMotor;
    private VoltageSensor battery;
    private Feeder feeder;
    private PIDFCoefficients baseline, secondBaseline;
    private double ticks, ratio, maxMotorRPM, maxRollerRPM;
    private double targetRPM;
    private boolean on, pendingShot;
    private boolean boostMode = false;
    private State state = State.STOPPED;
    private String fault = "";
    private double stableSince = Double.NaN, stateSince, recoverySince = Double.NaN;
    private double recoveryMs = Double.NaN;
    private double lastVoltageUpdate = -1e9, lastAppliedF = Double.NaN;

    /** Creates the shooter using the real clock, validates the hardware settings, and prepares both motors. */
    public ShooterVelocityController(HardwareMap map) {
        this(map, () -> System.nanoTime() / 1e6);
    }

    /** Creates the same controller with a supplied clock so tests can advance time without waiting. */
    ShooterVelocityController(HardwareMap map, DoubleSupplier clockMs) {
        this.clockMs = clockMs;
        try {
            motor = map.get(DcMotorEx.class, ShooterConstants.motorName);
            motor.setPower(0);
            secondMotor = map.get(DcMotorEx.class, ShooterConstants.secondMotorName);
            secondMotor.setPower(0);
            if (motor == secondMotor) throw new IllegalArgumentException("Two distinct launcher motors required");
            if (!ShooterConstants.hardwareConfirmed) throw new IllegalArgumentException("Confirm both motor names/directions, encoder counts and equal pulley ratio");
            ticks=ShooterConstants.ticksPerMotorRevolution;
            ratio=ShooterConstants.rollerRevolutionsPerMotorRevolution;
            maxMotorRPM=ShooterConstants.maxMotorRPM;
            maxRollerRPM=ShooterConstants.maxRollerRPM;
            for (double v : new double[]{ticks,ratio,maxMotorRPM,maxRollerRPM})
                if (!positive(v)) throw new IllegalArgumentException("Set encoder counts, ratio and operating limits");
            motor.setDirection(ShooterConstants.motorDirection);
            DcMotor.RunMode mode = ShooterConstants.usePidfInMainTeleOp ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
            motor.setMode(mode);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            secondMotor.setDirection(ShooterConstants.secondMotorDirection);
            secondMotor.setMode(mode);
            secondMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            secondBaseline = secondMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            baseline = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            for (VoltageSensor sensor : map.voltageSensor) { battery=sensor; break; }
            applyPIDF();
            setRollerRPM(ShooterConstants.targetRollerRPM);

        } catch (RuntimeException e) { fail("Initialization: " + e.getMessage()); }
    }
    /** Returns true only for a finite number greater than zero; rejects NaN and infinity. */
    private static boolean positive(double v) { return Double.isFinite(v) && v > 0; }
    /** Reads the controller clock in milliseconds for stability checks and timeouts. */
    private double now() { return clockMs.getAsDouble(); }
    /** Attaches the optional ball feeder and immediately stops it until a shot is allowed. */
    public void attachFeeder(Feeder value) { feeder=value; feeder.stop(); }
    /** Applies the configured PIDF override or restores each motor's saved gains; cancels feeding and restarts readiness checks. */
    public void applyPIDF() {
        if (!fault.isEmpty()) return;
        try {
            apply(motor, baseline, ShooterConstants.overridePIDF,
                    ShooterConstants.p, ShooterConstants.i, ShooterConstants.d, ShooterConstants.f);
            apply(secondMotor, secondBaseline, ShooterConstants.overridePIDF,
                    ShooterConstants.p, ShooterConstants.i, ShooterConstants.d, ShooterConstants.f);
            stableSince=Double.NaN; recoverySince=Double.NaN; recoveryMs=Double.NaN;
            pendingShot=false;
            if (feeder != null) feeder.stop();
            if (on) enter(State.SPINNING_UP,now());
        } catch (RuntimeException e) { fail("PIDF: " + e.getMessage()); }
        lastAppliedF = Double.NaN; lastVoltageUpdate = -1e9;
    }

    /** Validates and applies custom gains to one motor, or restores that motor's saved SDK coefficients. */
    private void apply(DcMotorEx motor, PIDFCoefficients baseline, boolean override,
                       double p, double i, double d, double f) {
        if (override) {
            for (double v : new double[]{p,i,d,f})
                if (!Double.isFinite(v) || v < 0) throw new IllegalArgumentException("Invalid PIDF");
            motor.setVelocityPIDFCoefficients(p,i,d,f);
        } else motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, baseline);
    }

    /** Rescales F for the current battery voltage so kF tuned at 12V holds as the battery drains. */
    private void compensateVoltage(double t) {
        if (!ShooterConstants.usePidfInMainTeleOp || !ShooterConstants.overridePIDF || battery == null) return;
        if (t - lastVoltageUpdate < 500) return;            // hub writes are slow, so only every 0.5 s
        lastVoltageUpdate = t;
        double v = battery.getVoltage();
        if (!(v > 8)) return;                                // ignore bad or zero readings
        double f = ShooterConstants.f * (12.0 / v);
        if (!Double.isNaN(lastAppliedF) && Math.abs(f - lastAppliedF) < 0.02 * ShooterConstants.f) return;
        lastAppliedF = f;
        motor.setVelocityPIDFCoefficients(ShooterConstants.p, ShooterConstants.i, ShooterConstants.d, f);
        secondMotor.setVelocityPIDFCoefficients(ShooterConstants.p, ShooterConstants.i, ShooterConstants.d, f);
    }
    /** Sets the shared roller speed target. Invalid targets latch a fault; changing the target cancels feeding and requires fresh stability. */
    public void setRollerRPM(double rpm) {
        if (!fault.isEmpty()) return;
        if (!validRPM(rpm,maxRollerRPM,maxMotorRPM,ratio)) {
            fail("Target outside configured roller/motor RPM limits"); return;
        }
        if (on && rpm == 0) stop();
        if (rpm == targetRPM) return;
        targetRPM=rpm;
        pendingShot=false;
        if (feeder != null) feeder.stop();
        stableSince=Double.NaN; recoverySince=Double.NaN; recoveryMs=Double.NaN;
        if (on) enter(State.SPINNING_UP, now());
    }
    /** Checks that the requested roller RPM is finite, nonnegative, and within both roller and motor limits. */
    private boolean validRPM(double rpm, double wheelMax, double motorMax, double ratio) {
        return Double.isFinite(rpm) && rpm >= 0 && rpm <= wheelMax && rpm/ratio <= motorMax;
    }
    /** Starts speed control when enabled with a positive target, or stops the shooter when disabled. */
    public void setLauncher(boolean enabled) {
        if (!enabled) { stop(); return; }
        if (on || !fault.isEmpty()) return;
        if (!positive(targetRPM)) { fail("Set a positive roller RPM target"); return; }
        on=true; stableSince=Double.NaN; enter(State.SPINNING_UP,now());
    }
    /** Queues one feed pulse if the shooter and feeder allow it; returns false for duplicate requests or unavailable feeding. */
    public boolean requestShot() {
        if (!on || !fault.isEmpty() || feeder == null || !ShooterConstants.feedingEnabled
                || pendingShot || state == State.FEEDING || state == State.RECOVERING) return false;
        pendingShot=true; return true;
    }
    /** Commands both motor speeds, checks stable RPM, advances feeding and recovery, and stops the shooter on invalid settings or timeouts. */
    public void update() {
        if (!on || !fault.isEmpty()) return;
        try {
            double t=now();
            compensateVoltage(t);
            if (!positive(ShooterConstants.toleranceFraction) || ShooterConstants.toleranceFraction >= 1
                    || !Double.isFinite(ShooterConstants.stabilizationMs) || ShooterConstants.stabilizationMs < 0
                    || !positive(ShooterConstants.spinupTimeoutMs)) {
                fail("Invalid readiness/timeout configuration"); return;
            }
            // SDK velocity uses ticks/second; ratios are wheel rev / motor rev.
            // Both motors drive the SAME shaft: never command different roller targets.
            double velocity = targetRPM/ratio*ticks/60.0;
            if (ShooterConstants.usePidfInMainTeleOp) {
                double avgRPM = (getActualRollerRPM() + getSecondMotorRPM() * ratio) / 2.0;
                double error = targetRPM - avgRPM;
                if (!ShooterConstants.useRecoveryBoost) boostMode = false;
                else if (error > ShooterConstants.boostEnterRPM) boostMode = true;
                else if (error <= ShooterConstants.boostExitRPM) boostMode = false;
                if (boostMode) {
                    motor.setPower(ShooterConstants.boostPower);
                    secondMotor.setPower(ShooterConstants.boostPower);
                } else {
                    motor.setVelocity(velocity);
                    secondMotor.setVelocity(velocity);
                }
            } else {
                double volts = battery == null ? 12.0 : battery.getVoltage();
                if (!(volts > 8)) volts = 12.0;
                double power = Math.min(1.0, Math.max(0.0, targetRPM / ShooterConstants.openLoopFullSpeedRPM * 12.0 / volts));
                motor.setPower(power);
                secondMotor.setPower(power);
            }
            boolean within=withinTolerance();
            if (!within) stableSince=Double.NaN;
            else if (Double.isNaN(stableSince)) stableSince=t;
            boolean stable=within && t-stableSince >= ShooterConstants.stabilizationMs;
            if (state == State.FEEDING) {
                if (!ShooterConstants.feedingEnabled) { feeder.stop(); pendingShot=false; stableSince=Double.NaN; stable=false; enter(State.RECOVERING,t); }
                else if (!validFeedTiming() || t-stateSince >= ShooterConstants.feedTimeoutMs) {
                    fail("Feed timeout: inspect for jam before re-init"); return;
                } else if (!within || t-stateSince >= ShooterConstants.feedPulseMs) {
                    feeder.stop(); stableSince=Double.NaN; stable=false; enter(State.RECOVERING,t);
                }
            }
            if ((state == State.FEEDING || state == State.RECOVERING || state == State.READY)
                    && !within && Double.isNaN(recoverySince)) { recoverySince=t; recoveryMs=Double.NaN; }
            if (state == State.READY && !within) enter(State.RECOVERING,t);
            if ((state == State.SPINNING_UP || state == State.RECOVERING) && stable) {
                if (!Double.isNaN(recoverySince)) { recoveryMs=t-recoverySince; recoverySince=Double.NaN; }
                enter(State.READY,t);
            }
            if (ShooterConstants.usePidfInMainTeleOp && state == State.SPINNING_UP && t-stateSince >= ShooterConstants.spinupTimeoutMs) {
                fail("Speed timeout: inspect load, encoders and possible jam"); return;
            }
            if (state == State.READY && pendingShot) {
                pendingShot=false;
                if (ShooterConstants.feedingEnabled && feeder != null) {
                    if (!validFeedTiming()) { fail("Configure feed pulse and longer feed timeout"); return; }
                    recoveryMs=Double.NaN; recoverySince=Double.NaN;
                    feeder.roll(true); enter(State.FEEDING,t);
                }
            }
        } catch (RuntimeException e) { fail("Shooter hardware: " + e.getMessage()); }
    }
    /** Requires a positive feed pulse and a longer positive watchdog timeout. */
    private boolean validFeedTiming() {
        return positive(ShooterConstants.feedPulseMs) && positive(ShooterConstants.feedTimeoutMs)
                && ShooterConstants.feedTimeoutMs > ShooterConstants.feedPulseMs;
    }
    /** Checks each motor's estimated roller RPM against the target independently so averaging cannot hide a bad reading. */
    private boolean withinTolerance() {
        // Check each encoder separately; averaging could hide one slow/reversed motor.
        return Math.abs(targetRPM-getActualRollerRPM()) <= targetRPM*ShooterConstants.toleranceFraction
                && Math.abs(targetRPM-getSecondMotorRPM()*ratio) <= targetRPM*ShooterConstants.toleranceFraction;
    }
    /** Changes the shooter state and records when that state began for timeout checks. */
    private void enter(State next, double t) { state=next; stateSince=t; }
    /** Latches a fault message and stops the shooter; reinitialize the controller to clear the fault. */
    private void fail(String reason) { fault=reason; stop(); }
    /** Provides an alternate name for stopping both shooter motors and the feeder. */
    public void stopShooter() { stop(); }
    /** Cancels pending shots and stops the feeder and both motors, attempting every stop even if one hardware call fails. */
    public void stop() {
        on=false; pendingShot=false; stableSince=Double.NaN; recoverySince=Double.NaN;
        state=State.STOPPED;
        // Attempt every stop even if one device fails.
        try { if (feeder != null) feeder.stop(); } catch (RuntimeException e) { fault="Feeder stop: "+e.getMessage(); }
        for (DcMotorEx device : new DcMotorEx[]{motor,secondMotor}) {
            try { if (device != null) device.setPower(0); }
            catch (RuntimeException e) { fault="Motor stop: "+e.getMessage(); }
        }
    }
    /** Provides an alternate name for checking whether the shooter is ready to feed. */
    public boolean isShooterReady() { return isReady(); }
    /** Returns true only when enabled, fault-free, in READY state, and both motor speeds are currently within tolerance. */
    public boolean isReady() { return on && fault.isEmpty() && state == State.READY && withinTolerance(); }
    /** Reports whether shooter control is enabled; this does not mean the roller has reached its target. */
    public boolean isLauncherOn() { return on; }
    /** Returns the current stage: stopped, spinning up, ready, feeding, or recovering. */
    public State getState() { return state; }

    public boolean isBoosting() { return boostMode; }
    /** Returns the latched fault description, or an empty string when no fault has been recorded. */
    public String getFault() { return fault; }
    /** Reads the second motor encoder speed in ticks per second, or NaN if that motor is unavailable. */
    public double getSecondMotorVelocity() { return secondMotor == null ? Double.NaN : secondMotor.getVelocity(); }
    /** Converts the second motor encoder speed to motor RPM using the configured encoder counts. */
    public double getSecondMotorRPM() { return getSecondMotorVelocity()*60/ticks; }
    /** Converts the first motor encoder speed to motor RPM using the configured encoder counts. */
    public double getActualMotorRPM() { return getMotorVelocity()*60/ticks; }
    /** Estimates roller RPM from the first motor and pulley ratio; motor encoders cannot reveal belt slip. */
    public double getActualRollerRPM() { return getActualMotorRPM()*ratio; }
    /** Converts roller RPM and nominal wheel diameter to rim speed in meters per second; this is not measured ball exit speed. */
    public static double rollerSurfaceSpeedMps(double rollerRPM) {
        double diameterMm = ShooterConstants.rollerDiameterMm;
        if (!positive(diameterMm) || !Double.isFinite(rollerRPM)) return Double.NaN;
        return Math.PI * (diameterMm / 1000.0) * rollerRPM / 60.0;
    }
    /** Returns the requested roller RPM, which is retained when the shooter is stopped. */
    public double getTargetRollerRPM() { return targetRPM; }
    /** Returns milliseconds from an observed speed drop to stable readiness, or NaN when no recovery measurement is available. */
    public double getRecoveryMs() { return recoveryMs; }
    /** Converts the roller target to motor encoder ticks per second; returns zero while shooter control is disabled. */
    public double getTargetVelocity() { return on ? targetRPM/ratio*ticks/60 : 0; }
    /** Reads the first motor encoder speed in ticks per second, or NaN if that motor is unavailable. */
    public double getMotorVelocity() { return motor == null ? Double.NaN : motor.getVelocity(); }
    /** Returns target minus measured first-motor speed in ticks per second; positive means below the commanded speed. */
    public double getVelocityError() { return getTargetVelocity()-getMotorVelocity(); }
    /** Reads battery voltage from the available sensor, or returns NaN if no sensor was found. */
    public double getBatteryVoltage() { return battery == null ? Double.NaN : battery.getVoltage(); }
    /** Adds shooter state, faults, both encoder speeds, errors, recovery time, battery voltage, and gains to telemetry. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Shooter state / ready", "%s / %s",state,isReady());
        telemetry.addData("Shooter fault (re-init to clear)",fault);
        telemetry.addData("Target roller / actual motor / estimated roller RPM", "%.0f / %.0f / %.0f",targetRPM,getActualMotorRPM(),getActualRollerRPM());
        telemetry.addData("Second motor / estimated roller RPM", "%.0f / %.0f",getSecondMotorRPM(),getSecondMotorRPM()*ratio);
        telemetry.addData("Roller RPM error motor 1 / motor 2", "%.0f / %.0f",targetRPM-getActualRollerRPM(),targetRPM-getSecondMotorRPM()*ratio);
        telemetry.addData("Motor RPM difference (not proof of slip)",getActualMotorRPM()-getSecondMotorRPM());
        telemetry.addData("Second motor ticks per second",getSecondMotorVelocity());
        telemetry.addData("Target / actual encoder ticks per second", "%.1f / %.1f", getTargetVelocity(),getMotorVelocity());
        telemetry.addData("Nominal roller diameter mm / Shore A", "%.1f / %d",
                ShooterConstants.rollerDiameterMm, ShooterConstants.rollerDurometerShoreA);
        telemetry.addData("Target rim speed m/s (not ball speed)",rollerSurfaceSpeedMps(targetRPM));
        telemetry.addData("Estimated rim speed m/s from motor 1 / 2", "%.2f / %.2f",
                rollerSurfaceSpeedMps(getActualRollerRPM()),rollerSurfaceSpeedMps(getSecondMotorRPM()*ratio));
        telemetry.addData("Recovery ms (NaN = no observed drop)",recoveryMs);
        telemetry.addData("Battery V",getBatteryVoltage());
        telemetry.addData("Feed enabled",ShooterConstants.feedingEnabled);
        if (baseline != null && secondBaseline != null) {
            telemetry.addData("Motor 1 PIDF",motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));
            telemetry.addData("Motor 2 PIDF",secondMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));
        }
    }
}
