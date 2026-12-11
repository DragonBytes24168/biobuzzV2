# Shared-shaft shooter velocity PIDF

Two goBILDA motors rated at 6000 RPM drive one 3-inch (76.2 mm), 30 Shore A VEX roller through nominal 1:1 TPU95A belt drives. Both motors receive the same shaft-speed target. Motor encoders cannot directly measure belt slip or wheel deformation.

## Integration and compatibility

- `constants/ShooterConstants.java` contains Dashboard configuration.
- `subsystems/ShooterVelocityController.java` contains the two SDK velocity PIDF controllers, readiness checks, recovery timing and optional feed state machine.
- `testingopmode/ShooterPIDFTest.java` registers **Two Motor Roller PIDF Test**.
- `subsystems/Feeder.java` is an optional CRServo adapter for the earlier feeding mechanism. It is only attached by the test OpMode when feeding is explicitly enabled.
- `opmode/teleop/MainTeleOp.java` selects the controller once during initialization.

`usePidfInMainTeleOp=false` preserves the existing launchTop/launchBottom launcher at 0.65 power, left-bumper activation and right-bumper intake controls. The original Launcher explicitly restores RUN_WITHOUT_ENCODER after a velocity test. The turret, drivetrain, auto-aim toggle and existing disabled drive/aim sections are preserved. The old project's Robot, drivetrain, autonomous routines and commented prototype code are not copied into this different architecture.

After robot testing, set `usePidfInMainTeleOp=true` and reinitialize Main TeleOp to use the PIDF controller on the same left bumper. A configuration fault stops PIDF operation; it never silently switches to open-loop power. Main TeleOp does not attach a feeder or introduce a shooting button because this repository has no established feeder mapping/control. Its intake remains independent: if the intake physically pushes balls into the roller, that path is not covered by the optional feeder interlock and needs a confirmed staging design before automated shooting.

## Required hardware setup

Confirm motor names `launchTop` / `launchBottom` and directions FORWARD / REVERSE against the rebuilt robot. These match the existing repository; confirm physically that both motors assist the common shaft. Never command separate shaft-speed targets to these mechanically coupled motors.

The common `ticksPerMotorRevolution` remains zero until the exact encoder count for both identical motors is verified. Do not assume 28 ticks solely from the 6000 RPM rating. Set positive tested `maxMotorRPM`, `maxRollerRPM` and `targetRollerRPM`; these remain zero until established. Set `hardwareConfirmed=true` only after checking hardware settings. Hardware fields and initial targets are captured at initialization. Re-init after changing them. Shooting target updates are live in the test OpMode or through `setRollerRPM()`.

The 6000 RPM rating is recorded separately, not selected as the shooting target or a guaranteed loaded speed. `rollerRevolutionsPerMotorRevolution=1`, `rollerDiameterMm=76.2`, and `rollerDurometerShoreA=30` reflect the supplied mechanical design.

## Conversions and gains

For encoder counts N per motor-shaft revolution and ratio R = roller revolutions / motor-shaft revolution:

    motorRPM = rollerRPM / R
    ticksPerSecond = rollerRPM * N / (60 * R)
    estimatedRollerRPM = measuredTicksPerSecond * 60 / N * R
    nominalRimSpeedMps = pi * (rollerDiameterMm / 1000) * rollerRPM / 60

Each motor receives the same ticks/second command because the two motors and ratios are identical. At 6000 motor RPM, each encoder reports 100*N ticks/second (2800 only IF N=28). Two motors do not double shaft speed or encoder counts per motor.

| Roller RPM | Nominal rim speed (m/s) |
| --- | --- |
| 3000 | 11.97 |
| 4000 | 15.96 |
| 5000 | 19.95 |
| 6000 | 23.94 |

These are geometry examples, not recommended test targets, wheel speed ratings or predictions of ball speed. Shore A hardness does not determine a numerical PIDF or compression correction. Real trajectory depends on hood geometry, ball compression, wheel deformation and slip.

Each motor uses RUN_USING_ENCODER and its captured SDK PIDF coefficients by default. There is no competing software PID loop. With `overridePIDF=true`, p/i/d/f apply the same explicitly selected gains to both motors. Do not enable the override with its initial zero-valued fields; first record both displayed baselines and choose a deliberate starting set. If their baselines differ, resolve motor configuration differences before assuming a shared override is appropriate. Disabling override and applying restores each captured baseline. Controller coefficients can persist between OpModes; record baselines before tuning.

Tune target RPM first at a fixed position. For response problems, vary one gain at a time and record steady error, overshoot, recovery time and battery voltage: F for feedforward, P for immediate error correction, I sparingly for persistent error, D only when damping helps despite velocity noise. Applying gains cancels a feed and resets readiness/recovery measurement. PIDF cannot compensate for insufficient torque or mechanical slipping.

## Test procedure and controls

Start with a secured robot, no balls, and `feedingEnabled=false`. The motor-only test requires no feeder device. A starts, B stops, D-pad up/down changes target by 50 RPM, X requests one feed pulse, and Y applies PIDF settings. Exceeding a configured speed limit latches a fault; fix the setting and re-init. The test reports feeder initialization errors continuously instead of hiding them.

Check direction and tachometer speed against both encoder readings. Verify B and OpMode STOP remove power (FLOAT permits coast-down). After selecting an attainable target, repeat controlled ball trials at the same pose and battery conditions. Save useful Dashboard values into source; runtime edits do not rewrite Java files.

For optional feeding, confirm `feederName`, `feederPower` (legacy starting value -0.90), measured `feedPulseMs`, and a strictly longer `feedTimeoutMs`. Enable feeding and re-init to attach the device. Do not infer successful shots or ball counts from pulse completion. No ball sensor is assumed.

STOPPED -> SPINNING_UP -> READY -> FEEDING -> RECOVERING -> READY. Both encoders independently must remain within tolerance; averaging cannot hide a slow or reversed motor. Initial examples are 5% tolerance and 200 ms stabilization. Either motor losing speed ends a feed on the next update. Completed pulses also require fresh stabilization. Overlapping feed requests are rejected.

Recovery time is measured from the first observed speed drop through completion of the stabilization window; NaN means no drop observed in that cycle. A pulse does not prove a ball launched. Initial spinup/recovery timeouts are 10000/3000 ms. Faults stop both motors and the attached feeder and require re-init. Software watchdogs need the OpMode loop to keep running.

## Validation and rollback

Run from the repository root:

    python3 tests/check_shooter.py
    ./gradlew :TeamCode:assembleDebug

Use your installed Android SDK through ANDROID_HOME or local.properties. The Python checks compile production controller, feeder, original launcher and Main TeleOp code against SDK test doubles. They verify conversions, dual-encoder readiness, feed/recovery behavior, PIDF restore, limits, missing/duplicate hardware, watchdogs, stop, preserved original controls and exclusive controller selection. They are not a physical robot simulation or on-robot validation.

Quick behavior rollback: set `usePidfInMainTeleOp=false`, stop and reinitialize Main TeleOp. This restores the original power-controlled launcher. For complete source rollback, revert the integration commit with `git revert <integration-commit-sha>` and rebuild. Revert creates a new commit without discarding later team history. If integrated using a merge commit, use `git revert -m 1 <merge-commit-sha>` instead. Do not use a hard reset on shared branches.

The pre-integration repository revision is `bc06396fa73fe8262276566ed2cfbc5f44a394e9`. New functionality is isolated on `feature/shared-shaft-pidf` before integration into master. No robot deployment is performed by these build checks.

## Timed shooting scenarios

Run `python3 tests/simulate_shooter.py --output-dir /tmp/biobuzz-shooter-simulation` to produce `scenario-results.txt` and `shooter-trace.csv`. The simulation compiles the actual production ShooterVelocityController with SDK test doubles and injects a virtual clock through a package-private constructor. Normal robot construction still uses System.nanoTime. Neither the runner nor the scenarios changes the hardware defaults in ShooterConstants.

The scenarios cover queued spinup, repeated feed requests over 120 simulated seconds, an unattainable speed, persistent stall after feeding, one stopped encoder, reversed encoder feedback, nonfinite velocity, stop during feeding, target changes during feeding, disabling feeding, a control-loop gap, intermittent readiness, and an unobservable belt-slip case.

Synthetic fixtures use 28 ticks/revolution, a 4000 RPM target, 5000 RPM operating limits, a 250 ms illustrative first-order motor response, 20 ms updates, 150 ms feed pulses, and imposed 30% speed drops. These are test inputs only, not verified encoder specifications, recommended gains/targets, measured recovery, a prediction of throughput, or an emulation of hub PIDF firmware. Fault scenarios intentionally supply other speed patterns. No game rules, scoring, ball flight, drivetrain physics or turret motion are modeled. The existing Main TeleOp compatibility tests use Intake/Turret spies and therefore do not validate those mechanisms.

The belt-slip case intentionally confirms that valid motor-speed feedback can leave READY true despite an unmeasured loss of roller speed. The loop-gap case confirms a watchdog can stop outputs only after execution resumes. On-robot testing must verify these limits, actual feed travel, compression, slip and trajectories.
