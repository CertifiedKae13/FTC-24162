package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * The two launch gears of the catapult. The two motors are sent OPPOSITE power values (launch1 gets +p, launch2 gets -p:
 * same size, opposite sign), and launch2 is also set REVERSED while launch1 is not. NOTE: those two settings together
 * turn both gears the same way on the arm; if the gears are meshed and fight each other (stall, battery drain), set
 * LAUNCH2_POWER_SIGN to +1.0 so both get the same value. Power is the project's -1..1 scale (the launch1 value):
 *   LAUNCH = NEGATIVE power, held constant for the whole run, then cut (the motors FLOAT)
 *   LOWER  = POSITIVE power, ramped the same way, for as long as you ask, then FLOAT.
 *
 * fire(power, seconds) starts both and update() (call every loop) stops them when the time is up. Non-blocking, so
 * it works in an OpMode loop or a LinearOpMode. Missing motors are skipped (no crash).
 */
public class Launcher {
    // Which way each motor turns for +power. They differ on purpose (mirrored mounting). If the catapult goes the
    // wrong way, flip BOTH flags together; flipping only one makes the gears fight each other.
    public static final boolean LAUNCH1_REVERSED = false;
    public static final boolean LAUNCH2_REVERSED = false;
    /** launch2 gets this times the launch power: -1.0 = opposite of launch1 (as asked), +1.0 = the same value as launch1. */
    public static final double LAUNCH2_POWER_SIGN = -1.0;

    /** Soft start: power may rise at most this much per second (0 -> 1 in 0.5 s). A flywheel switched straight to full
     *  power from rest draws its stall current for a moment, which can sag the battery and brown out the hub. */
    public static final double RAMP_PER_S = 2.0;
    /** Launch time: with the 2.0/s ramp the motors reach full power at 0.5 s, and power is cut right then. */
    public static final double LAUNCH_SECONDS = 0.5;
    private static final double LAUNCH_SIGN = -1.0;   // launching = negative power
    private static final double LOWER_SIGN = 1.0;     // lowering = positive power

    private final DcMotor launch1, launch2;
    private double current;                       // power actually applied right now
    private final ElapsedTime rampTimer = new ElapsedTime();
    private final ElapsedTime timer = new ElapsedTime();
    private double power, seconds, dirSign = LAUNCH_SIGN;
    private boolean running;

    public Launcher(HardwareMap hw) {
        launch1 = hw.tryGet(DcMotor.class, "launch1");
        launch2 = hw.tryGet(DcMotor.class, "launch2");
        setup(launch1, LAUNCH1_REVERSED);
        setup(launch2, LAUNCH2_REVERSED);
    }

    private static void setup(DcMotor m, boolean reversed) {
        if (m == null) return;
        m.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // gears coast down
        m.setPower(0.0);
    }

    public boolean hasHardware() { return launch1 != null && launch2 != null; }

    /** Launch: NEGATIVE power on both gears, up to `power` (0..1 size), for `seconds`, then cut (float). */
    public void fire(double power, double seconds) { start(power, seconds, LAUNCH_SIGN); }

    /** Launch for the standard LAUNCH_SECONDS (0.5 s: full power reached, then cut). */
    public void fire(double power) { fire(power, LAUNCH_SECONDS); }

    /** Lower the arm: POSITIVE power on both gears, up to `power` (0..1 size), for `seconds`, then float. */
    public void lower(double power, double seconds) { start(power, seconds, LOWER_SIGN); }

    private void start(double power, double seconds, double sign) {
        if (!(seconds > 0) || Double.isNaN(power)) return;
        this.dirSign = sign;
        this.power = Range.clip(Math.abs(power), 0.0, 1.0);
        this.seconds = seconds;
        timer.reset();
        rampTimer.reset();
        running = true;
        if (sign == LAUNCH_SIGN) { current = this.power; apply(dirSign * current); }   // launch starts at full strength
    }

    /** Call every loop: stops the gears when the time is up. */
    public void update() {
        double dt = Math.min(rampTimer.seconds(), 0.1);
        rampTimer.reset();
        if (running && timer.seconds() >= seconds) { stop(); return; }
        if (running) {
            if (dirSign == LAUNCH_SIGN) {
                // Launch (raise): holds the set power for the whole run (no taper), then is cut when the time is up.
                current = power;
            } else {
                current = Math.min(power, current + RAMP_PER_S * dt);   // lower: start weak, build up (unchanged)
            }
            apply(dirSign * current);
        }
    }

    public void stop() {
        running = false;
        current = 0.0;
        apply(0.0);
    }

    public boolean isRunning() { return running; }
    public double secondsLeft() { return running ? Math.max(0.0, seconds - timer.seconds()) : 0.0; }
    public double getPower() { return running ? dirSign * current : 0.0; }   // signed: - launching, + lowering

    /** Blocking convenience for a LinearOpMode: launch, wait the full time, stop. */
    public void fireAndWait(double power, double seconds, com.qualcomm.robotcore.eventloop.opmode.LinearOpMode op) {
        fire(power, seconds);
        while (op.opModeIsActive() && isRunning()) {
            update();
            op.idle();
        }
        stop();
    }

    private void apply(double p) {
        if (launch1 != null) launch1.setPower(p);
        if (launch2 != null) launch2.setPower(LAUNCH2_POWER_SIGN * p);   // -p: equal size, opposite sign
    }
}
