package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Controller test of the motor named "extension" in the robot configuration (gamepad 1):
 *   hold D-pad up   = forward at +power
 *   hold D-pad down = reverse at -power
 *   D-pad right / left = power +-0.05,  right / left bumper = power +-0.01   (0 to 1, starts at TEST_POWER)
 *   release         = stop (brake)
 * PASS / FAIL per direction comes from the encoder: while held, forward must count up and reverse must count down by at
 * least MIN_TICKS. After release the count must hold still. No encoder cable = FAIL (no ticks), even if it turns.
 * The normal "intake" motor runs from the same buttons at the same power and is judged the same way, so the two can be
 * compared side by side. A motor missing from the configuration shows FAIL; the other one is still tested.
 * WARNING: there are no travel limits here. Let go before the mechanism reaches an end.
 */
@TeleOp(name = "Extension Test", group = "Tools")
public class ExtensionTest extends LinearOpMode {
    private static final String MOTOR_NAME = "extension";
    private static final String INTAKE_NAME = "intake";
    private static final double TEST_POWER = 0.2;
    private static final double SETTLE_S = 0.5;      // after release, time to coast to a stop
    private static final double HOLD_S = 0.3;        // then the count is watched this long
    private static final double MIN_HOLD_S = 0.3;    // shorter presses are not judged
    private static final int MIN_TICKS = 10;
    private static final int MAX_STILL_TICKS = 5;

    private static final double MAX_POWER = 1.0;
    private double power = TEST_POWER;               // adjustable from the controller

    @Override
    public void runOpMode() {
        Tracker[] motors = {new Tracker(MOTOR_NAME), new Tracker(INTAKE_NAME)};
        telemetry.addData("Ready", "D-pad up / down (hold) moves '%s' and '%s' together. Press START.", MOTOR_NAME, INTAKE_NAME);
        for (Tracker m : motors) telemetry.addData(m.name, m.motor == null ? "NOT IN CONFIG" : "found");
        telemetry.update();
        waitForStart();

        int direction = 0;
        boolean prevRight = false, prevLeft = false, prevRb = false, prevLb = false;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive()) {
            boolean right = gamepad1.dpad_right, left = gamepad1.dpad_left, rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;
            if (right && !prevRight) adjust(0.05);
            if (left && !prevLeft) adjust(-0.05);
            if (rb && !prevRb) adjust(0.01);
            if (lb && !prevLb) adjust(-0.01);
            prevRight = right; prevLeft = left; prevRb = rb; prevLb = lb;
            int wanted = gamepad1.dpad_up ? 1 : gamepad1.dpad_down ? -1 : 0;
            boolean changed = wanted != direction;
            double held = timer.seconds();
            for (Tracker m : motors) m.update(wanted, direction, changed, held);
            if (changed) {
                direction = wanted;
                timer.reset();
            }
            telemetry.addData("Set power", "%.2f   (D-pad L/R +-0.05, bumpers +-0.01, max %.0f)", power, MAX_POWER);
            for (Tracker m : motors) m.show(wanted);
            telemetry.addLine("Hold D-pad up / down. Release to stop.");
            telemetry.update();
            idle();
        }
        for (Tracker m : motors) if (m.motor != null) m.motor.setPower(0.0);
    }

    private void adjust(double delta) {
        power = Math.max(0.0, Math.min(MAX_POWER, Math.round((power + delta) * 100) / 100.0));
    }

    /** One motor under test: drives it and keeps its own forward / reverse / stop results. */
    private class Tracker {
        final String name;
        final DcMotor motor;
        final String[] result = {"not tested (hold D-pad up)", "not tested (hold D-pad down)"};
        final boolean[] ok = new boolean[2];
        String stop = "not tested";
        boolean stopOk = true, checkingStop, settled;
        int startTicks, settledTicks, ticks;

        Tracker(String name) {
            this.name = name;
            motor = hardwareMap.tryGet(DcMotor.class, name);
            if (motor == null) return;
            // The intake is mounted the other way round from the extension: reverse it (this also flips its encoder count).
            if (INTAKE_NAME.equals(name)) motor.setDirection(DcMotor.Direction.REVERSE);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // raw power; the encoder is still read
            motor.setPower(0.0);
        }

        /** Call every loop; `changed` = the buttons changed, `held` = seconds the previous state lasted so far. */
        void update(int wanted, int previous, boolean changed, double held) {
            if (motor == null) return;
            motor.setPower(wanted * power);
            ticks = motor.getCurrentPosition();
            if (changed) {
                if (previous != 0 && held >= MIN_HOLD_S) {                  // a held run just ended: judge it
                    int i = previous > 0 ? 0 : 1;
                    int moved = ticks - startTicks;
                    ok[i] = moved * previous >= MIN_TICKS;
                    result[i] = (ok[i] ? "PASS" : "FAIL") + "  moved " + moved + " ticks"
                            + String.format(" (%.0f ticks/s)", Math.abs(moved) / held)
                            + (ok[i] ? "" : moved * previous <= -MIN_TICKS ? " (counted the wrong way)" : " (no movement seen)");
                }
                checkingStop = wanted == 0;
                settled = false;
                startTicks = ticks;
            } else if (checkingStop) {
                if (!settled && held >= SETTLE_S) {
                    settled = true;
                    settledTicks = ticks;
                } else if (settled && held >= SETTLE_S + HOLD_S) {
                    int crept = Math.abs(ticks - settledTicks);
                    stopOk = crept <= MAX_STILL_TICKS;
                    stop = (stopOk ? "PASS" : "FAIL") + "  crept " + crept + " ticks";
                    checkingStop = false;
                }
            }
        }

        void show(int wanted) {
            if (motor == null) {
                telemetry.addData(name + " OVERALL", "FAIL: no motor named '%s' in the active robot configuration", name);
                return;
            }
            telemetry.addData(name + " OVERALL", ok[0] && ok[1] && stopOk && stop.startsWith("PASS") ? "PASS"
                    : result[0].startsWith("FAIL") || result[1].startsWith("FAIL") || !stopOk ? "FAIL" : "testing");
            telemetry.addData("  Forward", result[0]);
            telemetry.addData("  Reverse", result[1]);
            telemetry.addData("  Stop", stop);
            telemetry.addData("  Power / encoder", "%.2f / %d", wanted * power, ticks);
        }
    }
}
