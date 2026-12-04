package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * Servo test for two servos named "servo1" and "servo2" (the names in the robot configuration).
 * Runs once after START: servo1 alone, then servo2 alone, then both together, each 0 -> 180 -> 0 degrees.
 * FTC servos use positions 0.0 - 1.0, where 0.0 is 0 degrees and 1.0 is 180 degrees on a standard servo.
 *
 * MANUAL STEPPING (gamepad 1), independent for each servo, +-0.01 per press, applied at once:
 *   servo1:  D-pad up = +0.01,  D-pad down = -0.01
 *   servo2:  Y = +0.01,         A = -0.01
 * PRESETS (gamepad 1), both servos at once: left trigger = position 1, right trigger = position 2, Start = position 3.
 * Nothing changes until you press one of these. The first press stops the automatic test where it is and the servos
 * stay at their current values, so you can step each one to the position where they match. Values are kept in 0..1.
 * The current values of both servos are shown on the Driver Station. Press STOP to end.
 */
@TeleOp(name = "Servo Test", group = "Tools")
public class ServoTest extends LinearOpMode {
    // ---- Names: must match the robot configuration ----
    private static final String SERVO1_NAME = "servo1";
    private static final String SERVO2_NAME = "servo2";

    // ---- Motion settings ----
    private static final double MIN_POS = 0.0;       // 0 degrees
    private static final double MAX_POS = 1.0;       // 180 degrees
    private static final double STEP = 0.01;         // automatic sweep: position change per step (smaller = smoother)
    private static final long STEP_DELAY_MS = 15;    // automatic sweep: delay between steps (larger = slower)
    private static final long PAUSE_MS = 1000;       // pause between phases
    private static final double MANUAL_STEP = 0.01;  // one manual press changes a servo by exactly this much
    private static final double TRIGGER_PRESSED = 0.5;   // a trigger counts as pressed past this

    // ---- Preset positions: {servo1, servo2} ----
    private static final double PRESET_1_SERVO1 = 0.0,  PRESET_1_SERVO2 = 1.0;    // left trigger
    private static final double PRESET_2_SERVO1 = 0.17, PRESET_2_SERVO2 = 0.88;   // right trigger
    private static final double PRESET_3_SERVO1 = 0.5, PRESET_3_SERVO2 = 0.0;   // Start button

    private Servo servo1, servo2;
    private double pos1 = MIN_POS, pos2 = MIN_POS;   // what each servo was last told to do
    private boolean manual;                          // true after the first manual press
    private String phase = "Ready";
    private boolean prevUp, prevDown, prevY, prevA, prevP1, prevP2, prevP3;

    @Override
    public void runOpMode() {
        servo1 = hardwareMap.get(Servo.class, SERVO1_NAME);   // get both servos from the configuration
        servo2 = hardwareMap.get(Servo.class, SERVO2_NAME);
        servo2.setDirection(Servo.Direction.REVERSE);          // servo2 is mounted reversed (same as the teleop)
        move(true, MIN_POS);                                   // start both at the low end
        move(false, MIN_POS);
        showStatus();
        waitForStart();

        phase = "Phase 1: servo1 alone (0 -> 180 -> 0)";
        sweep(true, false);
        pause();

        phase = "Phase 2: servo2 alone (0 -> 180 -> 0)";
        sweep(false, true);
        pause();

        phase = "Phase 3: servo1 and servo2 together (0 -> 180 -> 0)";
        sweep(true, true);
        pause();

        // Automatic test finished or interrupted: from here on only the manual controls act.
        phase = manual ? "Manual stepping" : "Test done (use the controls to step each servo)";
        while (opModeIsActive()) {
            pollManual();
            showStatus();
            idle();
        }
    }

    /** Send a position to servo1 (first == true) or servo2 and remember it. */
    private void move(boolean first, double pos) {
        pos = Range.clip(pos, MIN_POS, MAX_POS);
        if (first) { pos1 = pos; servo1.setPosition(pos); }
        else { pos2 = pos; servo2.setPosition(pos); }
    }

    /** Sweep the chosen servo(s) from MIN_POS to MAX_POS and back in small steps. A manual press ends the sweep. */
    private void sweep(boolean s1, boolean s2) {
        for (double pos = MIN_POS; pos <= MAX_POS && opModeIsActive() && !manual; pos += STEP) {   // forward
            if (s1) move(true, pos);
            if (s2) move(false, pos);
            autoStep();
        }
        for (double pos = MAX_POS; pos >= MIN_POS && opModeIsActive() && !manual; pos -= STEP) {   // back
            if (s1) move(true, pos);
            if (s2) move(false, pos);
            autoStep();
        }
    }

    /** One delay between automatic steps; also watches the manual buttons and shows the values. */
    private void autoStep() {
        pollManual();
        showStatus();
        sleep(STEP_DELAY_MS);
    }

    /** Read the manual buttons (one change per press); each servo is changed on its own and at once. */
    private void pollManual() {
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, y = gamepad1.y, a = gamepad1.a;
        if (up && !prevUp) step(true, +MANUAL_STEP);
        if (down && !prevDown) step(true, -MANUAL_STEP);
        if (y && !prevY) step(false, +MANUAL_STEP);
        if (a && !prevA) step(false, -MANUAL_STEP);
        prevUp = up; prevDown = down; prevY = y; prevA = a;

        // Presets: one press sends both servos to the preset values at once.
        boolean p1 = gamepad1.left_trigger > TRIGGER_PRESSED;
        boolean p2 = gamepad1.right_trigger > TRIGGER_PRESSED;
        boolean p3 = gamepad1.start;
        if (p1 && !prevP1) goPreset(1, PRESET_1_SERVO1, PRESET_1_SERVO2);
        if (p2 && !prevP2) goPreset(2, PRESET_2_SERVO1, PRESET_2_SERVO2);
        if (p3 && !prevP3) goPreset(3, PRESET_3_SERVO1, PRESET_3_SERVO2);
        prevP1 = p1; prevP2 = p2; prevP3 = p3;
    }

    private void goPreset(int number, double servo1Pos, double servo2Pos) {
        manual = true;
        phase = "Preset " + number;
        move(true, servo1Pos);
        move(false, servo2Pos);
    }

    private void step(boolean first, double delta) {
        manual = true;
        phase = "Manual stepping";
        double current = first ? pos1 : pos2;
        move(first, Math.round((current + delta) * 100.0) / 100.0);   // rounded so values stay exact (no 0.1799999)
    }

    private void showStatus() {
        telemetry.addData("Status", phase);
        telemetry.addData("servo1", "%.2f   (D-pad up / down: +/- %.2f)", pos1, MANUAL_STEP);
        telemetry.addData("servo2", "%.2f   (Y / A: +/- %.2f)", pos2, MANUAL_STEP);
        telemetry.addLine("Presets: left trigger = 1, right trigger = 2, Start = 3");
        telemetry.update();
    }

    /** Pause between phases, still watching the manual buttons so a press is never missed. */
    private void pause() {
        long end = System.currentTimeMillis() + PAUSE_MS;
        while (opModeIsActive() && !manual && System.currentTimeMillis() < end) {
            pollManual();
            showStatus();
            sleep(20);
        }
    }
}
