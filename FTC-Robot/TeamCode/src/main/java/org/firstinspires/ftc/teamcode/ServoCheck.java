package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Checks servo0 - servo4 one at a time and ends with a table of which work.
 *
 * A servo sends nothing back, so the code cannot see it move: YOU watch it and answer.
 * While a servo is being tested it alternates between MIN_POS and MAX_POS every HOLD_S seconds.
 *   gamepad 1:  A = it moves (PASS)   B = it does not move (FAIL)   Y = go back one servo
 * A servo missing from the robot configuration is marked NOT IN CONFIG and skipped. Only the servo under test is
 * commanded. WARNING: the sweep is the full 0 - 1 range; keep clear, and narrow MIN_POS / MAX_POS if a mechanism can hit.
 */
@TeleOp(name = "Servo Check 0-4", group = "Tools")
public class ServoCheck extends LinearOpMode {
    private static final String[] NAMES = {"servo0", "servo", "servo2", "servo3", "servo4"};
    private static final double MIN_POS = 0.0;
    private static final double MAX_POS = 1.0;
    private static final double HOLD_S = 1.0;   // time at each end before moving to the other

    private static final String UNTESTED = "not tested", PASS = "PASS", FAIL = "FAIL", MISSING = "NOT IN CONFIG";

    @Override
    public void runOpMode() {
        Servo[] servos = new Servo[NAMES.length];
        String[] results = new String[NAMES.length];
        for (int i = 0; i < NAMES.length; i++) {
            servos[i] = hardwareMap.tryGet(Servo.class, NAMES[i]);
            if (servos[i] != null && "servo2".equals(NAMES[i])) servos[i].setDirection(Servo.Direction.REVERSE);   // as in the teleop
            results[i] = servos[i] == null ? MISSING : UNTESTED;
        }
        show(servos, results, -1, 0.0, "Press START. Watch each servo: A = moves, B = does not, Y = back");
        waitForStart();

        ElapsedTime hold = new ElapsedTime();
        boolean prevA = gamepad1.a, prevB = gamepad1.b, prevY = gamepad1.y;
        int i = next(servos, 0);
        while (opModeIsActive() && i < NAMES.length) {
            // Alternate ends; the timer restarts for every new servo, so each one starts at MIN_POS.
            double pos = (int) (hold.seconds() / HOLD_S) % 2 == 0 ? MIN_POS : MAX_POS;
            servos[i].setPosition(pos);

            boolean a = gamepad1.a, b = gamepad1.b, y = gamepad1.y;
            if ((a && !prevA) || (b && !prevB)) {
                results[i] = a && !prevA ? PASS : FAIL;
                i = next(servos, i + 1);
                hold.reset();
            } else if (y && !prevY) {
                int back = i - 1;
                while (back >= 0 && servos[back] == null) back--;
                if (back >= 0) { i = back; hold.reset(); }
            }
            prevA = a; prevB = b; prevY = y;

            if (i < NAMES.length) show(servos, results, i, pos, "A = moves   B = does not move   Y = back");
            idle();
        }

        while (opModeIsActive()) {   // final table stays up until STOP
            show(servos, results, -1, 0.0, "DONE. Press STOP.");
            idle();
        }
    }

    /** First servo at or after `from` that is in the configuration, or NAMES.length when there is none. */
    private static int next(Servo[] servos, int from) {
        while (from < servos.length && servos[from] == null) from++;
        return from;
    }

    private void show(Servo[] servos, String[] results, int current, double pos, String hint) {
        telemetry.addLine(hint);
        if (current >= 0) telemetry.addData("TESTING", "%s  (commanded %.2f, port %d)", NAMES[current], pos,
                servos[current].getPortNumber());
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addData(NAMES[i], "%s%s", results[i], i == current ? "   <--" : "");
        }
        telemetry.update();
    }
}
