package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Time-based auto (no encoders, no odometry): forward 0.3 s, wait 0.4 s, shoot once, strafe left 0.7 s. Standalone: own
 * drivetrain setup and timed move helpers. Reuses the Launcher shooter.
 *
 * 1. FORWARD: drive forward at FORWARD_POWER for FORWARD_SECONDS (0.3 s), then stop.
 * 2. SHOOT: after a SHOOT_DELAY_SECONDS (0.4 s) pause, the Launcher fires once (both launch motors, launch direction) at SHOT_POWER for SHOT_SECONDS, then the
 *    arm goes back DOWN (the Launcher's lower, positive power) for LOWER_SECONDS, then stops.
 * 3. STRAFE: strafe left at STRAFE_POWER for STRAFE_SECONDS (0.7 s), then stop.
 * This is the shared routine. The two autos you select are ShootIntakeShootRedAuto and ShootIntakeShootBlueAuto; they
 * only fix the alliance through lockAlliance() (shown on telemetry; the timed moves are the same for both).
 * Each step starts only after the one before it has finished.
 */
public abstract class ShootThenForwardAuto extends LinearOpMode {
    // ===== TUNABLE =====
    static final double SHOT_POWER = 1.0;                         // launch power, 0..1
    static final double SHOT_SECONDS = Launcher.LAUNCH_SECONDS;   // how long the launch motors run (0.5 s)
    static final double LOWER_POWER = 1.0;                        // power for taking the arm back down after a shot, 0..1
    static final double LOWER_SECONDS = 1.5;                      // how long it lowers: set so the arm just reaches the bottom
    static final double INTAKE_POWER = 1.0;                       // same as MainTeleOP2's intake-in power
    static final double INTAKE_SECONDS = 1.5;                     // timed intake run
    static final double STRAFE_POWER = -1.0;                      // strafe speed, negative = LEFT (drivetrain: +strafe is right)
    static final double STRAFE_SECONDS = 0.7;                     // how long it strafes left, then it stops
    static final double SHOOT_DELAY_SECONDS = 0.7;                // wait after the forward move finishes, before shooting

    static final double SERVO4_DELAY_SECONDS = 2.0;               // wait after servo4 turns, before the first movement
    static final double SERVO4_START_POSITION = 0.0, SERVO4_RANGE_DEG = 180.0, SERVO4_MOVE_DEG = 90.0;   // same as MainTeleOP2

    static final double FORWARD_SECONDS = 0.3;                    // timed forward move before the shot
    static final double FORWARD_POWER = 1.0;

    /** Override to fix the alliance: 1 = red, -1 = blue. */
    int lockAlliance() { return 1; }

    private Drivetrain2 drivetrain;
    private VoltageSensor voltageSensor;
    private final ElapsedTime clock = new ElapsedTime();

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        if (hardwareMap.voltageSensor.iterator().hasNext()) voltageSensor = hardwareMap.voltageSensor.iterator().next();
        drivetrain = new Drivetrain2(hardwareMap);
        drivetrain.stop();

        boolean red = lockAlliance() > 0;
        while (!isStarted() && !isStopRequested()) {
            drivetrain.stop();
            telemetry.addData("Alliance", red ? "RED" : "BLUE");
            telemetry.addData("Mode", "TIMED (no encoders / odometry)");
            telemetry.update();
        }
        if (isStopRequested()) return;
        try {
            runSequence();
        } finally {
            drivetrain.stop();
        }
    }

    void runSequence() {
        Launcher launcher = new Launcher(hardwareMap);

        Servo servo4 = hardwareMap.tryGet(Servo.class, "servo4");   // skipped if not in the configuration
        if (servo4 != null) {                               // 0. servo4 turns 90 degrees first, before any movement
            if (servo4 instanceof ServoImplEx) ((ServoImplEx) servo4).setPwmEnable();
            servo4.setPosition(SERVO4_START_POSITION + SERVO4_MOVE_DEG / SERVO4_RANGE_DEG);
        }
        pause(SERVO4_DELAY_SECONDS);                        // then wait 2 s (counted from after the turn) before any movement
        if (!opModeIsActive()) return;

        driveFor(FORWARD_POWER, FORWARD_SECONDS);           // 1. forward 0.3 s, then stop
        if (!opModeIsActive()) return;

        pause(SHOOT_DELAY_SECONDS);                         // wait 0.4 s after the move, drivetrain stopped
        if (!opModeIsActive()) return;

        shoot(launcher);                                    // 2. shoot once
        if (!opModeIsActive()) return;

        strafeFor(STRAFE_POWER, STRAFE_SECONDS);            // 3. strafe left 0.7 s, then stop
    }

    /** One shot: fire the Launcher, wait until it has stopped, then lower the arm and wait until that has stopped too. */
    private void shoot(Launcher launcher) {
        launcher.fire(SHOT_POWER, SHOT_SECONDS);
        waitFor(launcher);
        if (!opModeIsActive()) return;
        launcher.lower(LOWER_POWER, LOWER_SECONDS);
        waitFor(launcher);
    }

    /** Wait here until the Launcher's current move is over (drivetrain stopped). */
    private void waitFor(Launcher launcher) {
        while (opModeIsActive() && launcher.isRunning()) {
            launcher.update();
            pause(0.02);
        }
        launcher.stop();
    }

    // ===== Movement helpers (timed, open loop: no encoders, no odometry) =====

    /** Drive straight for `seconds` at `power` (positive = forward, negative = backward), then stop. */
    void driveFor(double power, double seconds) {
        double t0 = clock.seconds();
        while (opModeIsActive() && clock.seconds() - t0 < seconds) {
            drivetrain.drive(power, 0.0, 0.0, voltageScale());
            idle();
        }
        drivetrain.stop();
    }

    /** Strafe sideways for `seconds` at `power` (positive = right, negative = left), then stop. Timed, no distance control. */
    void strafeFor(double power, double seconds) {
        double t0 = clock.seconds();
        while (opModeIsActive() && clock.seconds() - t0 < seconds) {
            drivetrain.drive(0.0, power, 0.0, voltageScale());
            idle();
        }
        drivetrain.stop();
    }

    /** Wait `seconds`, drivetrain stopped. */
    void pause(double seconds) {
        double t0 = clock.seconds();
        while (opModeIsActive() && clock.seconds() - t0 < seconds) {
            drivetrain.stop();
            idle();
        }
    }

    private double voltageScale() {
        try {
            double v = voltageSensor == null ? Double.NaN : voltageSensor.getVoltage();
            if (Double.isNaN(v) || v < 8.0 || v > 16.8) return 1.0;
            return Range.clip(AutoConfig.NOMINAL_VOLTAGE / v, AutoConfig.MIN_VOLTAGE_SCALE, AutoConfig.MAX_VOLTAGE_SCALE);
        } catch (RuntimeException ex) {
            return 1.0;
        }
    }
}
