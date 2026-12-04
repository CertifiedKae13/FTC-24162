package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * Position check for servo2 and servo3, one named position at a time.
 *
 * To customize: edit POSITIONS below (add, remove or rename rows). Each row has its own name, a target per servo and a
 * note saying what the mechanism should look like there. A target of UNSET is never commanded until you set it.
 *
 * The servos send no position back, so there is no measured value or tolerance: YOU compare each servo with the note.
 * gamepad 1:
 *   D-pad left / right   choose the position
 *   LB / RB              choose servo2 / servo3 for editing
 *   D-pad up / down      edit that servo's target by 0.01 (an UNSET target starts at 0.50 on the first press)
 *   A                    send this position's targets
 *   X                    mark servo2: OK -> OUT OF POSITION -> OK
 *   Y                    mark servo3, the same way
 * Edits and marks last until the robot app restarts. Copy good values into POSITIONS to keep them.
 */
@TeleOp(name = "Servo 2-3 Position Check", group = "Tools")
public class ServoPositionCheck extends LinearOpMode {
    private static final double UNSET = Double.NaN;
    private static final double STEP = 0.01;
    private static final String[] NAMES = {"servo2", "servo3"};

    private static final class Position {
        final String name, note;
        final double[] target;                       // {servo2, servo3}
        final String[] mark = {"not checked", "not checked"};
        Position(String name, double servo2, double servo3, String note) {
            this.name = name;
            this.target = new double[]{servo2, servo3};
            this.note = note;
        }
    }

    // ===== EDIT HERE. servo2 values are MainTeleOP2's presets; the code has no servo3 values yet. =====
    private static final Position[] POSITIONS = {
            new Position("Position 1", 1.00, UNSET, "describe what both servos should look like"),
            new Position("Position 2", 0.88, UNSET, "describe what both servos should look like"),
            new Position("Position 3", 0.60, UNSET, "describe what both servos should look like"),
    };

    @Override
    public void runOpMode() {
        Servo[] servos = new Servo[NAMES.length];
        for (int i = 0; i < NAMES.length; i++) servos[i] = hardwareMap.tryGet(Servo.class, NAMES[i]);
        if (servos[0] != null) servos[0].setDirection(Servo.Direction.REVERSE);   // servo2 is mounted reversed (same as the teleop)
        int pos = 0, edit = 0;
        boolean sent = false;                        // true while the servos hold exactly what is shown
        boolean pl = false, pr = false, pu = false, pd = false, plb = false, prb = false, pa = false, px = false, py = false;
        show(servos, pos, edit, sent);
        waitForStart();
        while (opModeIsActive()) {
            boolean l = gamepad1.dpad_left, r = gamepad1.dpad_right, u = gamepad1.dpad_up, d = gamepad1.dpad_down;
            boolean lb = gamepad1.left_bumper, rb = gamepad1.right_bumper, a = gamepad1.a, x = gamepad1.x, y = gamepad1.y;

            if (l && !pl) { pos = (pos + POSITIONS.length - 1) % POSITIONS.length; sent = false; }
            if (r && !pr) { pos = (pos + 1) % POSITIONS.length; sent = false; }
            if (lb && !plb) edit = 0;
            if (rb && !prb) edit = 1;
            Position p = POSITIONS[pos];
            double delta = u && !pu ? STEP : d && !pd ? -STEP : 0.0;
            if (delta != 0.0) {
                double old = p.target[edit];
                p.target[edit] = Double.isNaN(old) ? 0.5 : Range.clip(Math.round((old + delta) * 100) / 100.0, 0.0, 1.0);
                p.mark[edit] = "not checked";        // a new target has not been checked
                sent = false;
            }
            if (a && !pa) {
                for (int i = 0; i < servos.length; i++) {
                    if (servos[i] != null && !Double.isNaN(p.target[i])) servos[i].setPosition(p.target[i]);
                }
                sent = true;
            }
            // A mark only counts after the shown targets were sent, and only for a servo that was really commanded.
            if (x && !px) mark(p, 0, servos, sent);
            if (y && !py) mark(p, 1, servos, sent);

            pl = l; pr = r; pu = u; pd = d; plb = lb; prb = rb; pa = a; px = x; py = y;
            show(servos, pos, edit, sent);
            idle();
        }
    }

    private static void mark(Position p, int i, Servo[] servos, boolean sent) {
        if (!sent || servos[i] == null || Double.isNaN(p.target[i])) return;
        p.mark[i] = "OK".equals(p.mark[i]) ? "OUT OF POSITION" : "OK";
    }

    private void show(Servo[] servos, int pos, int edit, boolean sent) {
        Position p = POSITIONS[pos];
        telemetry.addData("Position", "%s  (%d of %d)  %s", p.name, pos + 1, POSITIONS.length,
                sent ? "SENT" : "press A to send");
        telemetry.addData("Expect", p.note);
        StringBuilder out = new StringBuilder();
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addData((i == edit ? "> " : "  ") + NAMES[i], "%s   %s",
                    Double.isNaN(p.target[i]) ? "UNSET" : String.format("%.2f", p.target[i]),
                    servos[i] == null ? "NOT IN CONFIG" : p.mark[i]);
        }
        for (Position q : POSITIONS) {
            for (int i = 0; i < NAMES.length; i++) {
                if ("OUT OF POSITION".equals(q.mark[i])) out.append(NAMES[i]).append(" at ").append(q.name).append("; ");
            }
        }
        telemetry.addData("Out of position", out.length() == 0 ? "none marked" : out.toString());
        telemetry.addLine("dpad L/R position, U/D edit, LB/RB servo, A send, X servo2, Y servo3");
        telemetry.update();
    }
}
