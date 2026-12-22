package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Brings the catapult arm down after a shot, the way MainTeleOP2 does: motors off for 0.5 s, then lower at full strength from
 * the start, using velocity control that asks for more than the motors can reach so the hub gives everything it has.
 *
 * On top of that it watches the launch1 encoder: it keeps lowering while the arm is moving, and if the arm did not come down
 * it rests and tries again. Without a working encoder it lowers for LOWER_S once, like TeleOp.
 * Create it while the arm is DOWN: that position counts as 0. Call update() every loop.
 */
public class ShooterArm {
    // Same values as MainTeleOP2
    static final double REST_S = 0.5, LOWER_S = 0.5;
    static final double SPEED_FRACTION = 1.5;             // times the motor's no-load speed
    static final double LAUNCH1_SIGN = 1.0, LAUNCH2_SIGN = -1.0;

    static final double LOWER_MAX_S = 1.5;                // longest single try, while the arm is still moving
    static final int MAX_TRIES = 3;
    static final int MOVED_TICKS = 10;                    // the shot must show at least this much, or the encoder is not trusted
    static final double DOWN_FRACTION = 0.25;             // down = less than this part of the way up

    private enum State { IDLE, RESTING, LOWERING }

    private final DcMotorEx launch1, launch2;
    private final int downTicks;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime sinceMoved = new ElapsedTime();
    private State state = State.IDLE;
    private int upTicks, lastTicks, tries;

    public ShooterArm(HardwareMap hw) {
        launch1 = hw.tryGet(DcMotorEx.class, "launch1");
        launch2 = hw.tryGet(DcMotorEx.class, "launch2");
        downTicks = launch1 == null ? 0 : launch1.getCurrentPosition();
    }

    /** Call when a shot is over. */
    public void lower() {
        setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        run(0.0);
        upTicks = height();
        tries = 0;
        enter(State.RESTING);
    }

    /** Try again if the arm is still up. Does nothing if it is down or already being lowered. */
    public void lowerIfStillUp() {
        if (state != State.IDLE || !isStillUp()) return;
        tries = 0;
        enter(State.RESTING);
    }

    public void update() {
        if (state == State.RESTING) {
            if (tries == 0) upTicks = Math.max(upTicks, height());       // it may still be coasting up
            if (timer.seconds() < REST_S) return;
            tries++;
            lastTicks = height();
            sinceMoved.reset();
            enter(State.LOWERING);
            run(1.0);
        } else if (state == State.LOWERING) {
            if (Math.abs(height() - lastTicks) >= 3) { lastTicks = height(); sinceMoved.reset(); }
            double t = timer.seconds();
            boolean stillComing = isStillUp() && sinceMoved.seconds() < 0.3 && t < LOWER_MAX_S;
            if (t < LOWER_S || stillComing) { run(1.0); return; }
            run(0.0);
            enter(isStillUp() && tries < MAX_TRIES ? State.RESTING : State.IDLE);
        }
    }

    /** Stop lowering and give the motors back to the Launcher. */
    public void release() {
        state = State.IDLE;
        run(0.0);
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public boolean isLowering() { return state == State.LOWERING; }
    /** True until the arm is down or every try is used up. */
    public boolean isBusy() { return state != State.IDLE; }
    public boolean isStillUp() { return upTicks >= MOVED_TICKS && height() > upTicks * DOWN_FRACTION; }

    public String status() {
        return state + "  " + (upTicks < MOVED_TICKS ? "no encoder reading" : isStillUp() ? "UP" : "down")
                + "  ticks " + height() + " of " + upTicks + "  tries " + tries;
    }

    private void enter(State next) {
        state = next;
        timer.reset();
    }

    private int height() { return launch1 == null ? 0 : Math.abs(launch1.getCurrentPosition() - downTicks); }

    private void setMode(DcMotor.RunMode mode) {
        if (launch1 != null) launch1.setMode(mode);
        if (launch2 != null) launch2.setMode(mode);
    }

    private void run(double fraction) {
        if (launch1 != null) launch1.setVelocity(LAUNCH1_SIGN * fraction * maxTicksPerSecond(launch1));
        if (launch2 != null) launch2.setVelocity(LAUNCH2_SIGN * fraction * maxTicksPerSecond(launch2));
    }

    private static double maxTicksPerSecond(DcMotor m) {
        return SPEED_FRACTION * m.getMotorType().getMaxRPM() * m.getMotorType().getTicksPerRev() / 60.0;
    }
}
