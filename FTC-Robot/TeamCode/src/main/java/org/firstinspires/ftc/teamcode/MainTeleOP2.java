package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * PINEAPPLE TELEOP (driver on gamepad 1 only). Releasing the sticks briefly brakes the robot.
 * Manual translation holds heading when Pinpoint is ready and turn stick is neutral.
 * GAMEPAD 1 (driver): sticks drive. RT = shoot (raise, then lowers itself), LB = intake only on/off, RB (or LT) = full
 *   intake (intake + extension) on/off, double press LB / RB = intake only / full intake in reverse, X / A / B = servo0 + servo presets, D-pad up / down (hold) =
 *   move servo2 + servo3, Back = stop, settle, reset/calibrate.
 *   The launch motors run on encoder-regulated VELOCITY (RUN_USING_ENCODER + setVelocity), not on power.
 * Keep the robot stationary during INIT and calibration.
 */
@TeleOp(name = "Pineapple2", group = "Competition")
public class MainTeleOP2 extends OpMode {
    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final double MIN_VALID_VOLTAGE = 8.0;
    private static final double MAX_VALID_VOLTAGE = 16.8;
    private static final double MIN_VOLTAGE_SCALE = 0.80;
    private static final double MAX_VOLTAGE_SCALE = 1.0;     // no low-battery power boost (it made the sag worse)
    private static final double STICK_DEADBAND = 0.10;
    /** TeleOp only: no wheel ever gets more than this power (stops the robot tipping back on hard stops). */
    private static final double MAX_TELEOP_SPEED = 0.8;     // was 1: lower peak current with four drive motors
    private static final double DRIVE_RISE_PER_S = 3.0;      // drive wheels may gain at most this much power per second (0 -> 1 in 0.33 s)
    private static final double RELEASE_BRAKE_MAX = 0.3;     // strength of the brake after the sticks are released (was 0.6)
    // Mechanisms: names in the robot configuration. A motor that is not configured is skipped (no crash).
    private static final String INTAKE_NAME = "intake";
    private static final String LAUNCH1_NAME = "launch1";
    private static final String LAUNCH2_NAME = "launch2";
    // Servos (normalized 0..1) stay where they are until a
    // button is pressed.
    private static final String SERVO0_NAME = "servo0";
    private static final String SERVO_NAME = "servo";
    private static final String SERVO2_NAME = "servo2";
    private static final String SERVO3_NAME = "servo3";
    // "extension" is an extra intake (mounted higher): it has no controls of its own and always does what the intake does.
    private static final String EXTENSION_NAME = "extension";
    private static final double TRIGGER_PRESSED = 0.5;   // a trigger counts as pressed past this
    // Low-battery robustness: a servo told to move ONCE can miss it if the servo rail sags at that moment (the move starts
    // while the drive / launch motors are pulling current), and nothing ever asks again. So the target is re-sent every loop.
    // X / A / B = servo0 + servo presets (their original values).
    private static final double PRESET_X_SERVO0 = 0.0,  PRESET_X_SERVO = 1.0;
    private static final double PRESET_A_SERVO0 = 0.17, PRESET_A_SERVO = 0.88;
    private static final double PRESET_B_SERVO0 = 0.36, PRESET_B_SERVO = 0.6;
    // servo2 + servo3 move together on D-pad up / down, servo3 always SERVO3_BELOW below servo2. The first D-pad press
    // starts from this position, because until then the code does not know where they are.
    private static final double DPAD_START_SERVO2 = 0.5;
    private static final double SERVO3_BELOW = 0.1;
    private static final double SERVO_RATE_PER_S = 0.7;  // speed while D-pad up / down is held (full range in about 3 s)
    private static final double DOUBLE_PRESS_S = 0.5;    // two presses of the same bumper this close together = double press
    private static final double INTAKE_POWER = 1.0;      // flip the sign if it spins the wrong way
    // Target = this multiple of the motor's free (no-load) speed. Above 1.0 on purpose: the target is then never reached, so
    // the velocity controller always demands more and runs the motor at 100% power instead of settling a little below it
    // (at exactly 1.0 a fresh battery above 12 V, or a light load, lets the controller back off the power).
    private static final double LAUNCH_SPEED_FRACTION = 1.5;
    private static final double SHOT_POWER = 1.0;            // shooting / lowering always runs at full power
    // Travel limits for the shooter arm, in launch1 encoder ticks counted from where the arm is at START (0 = rest).
    // NaN = no limit. MEASURE: watch the "Arm ticks" line, move the arm by hand/at low power to each end, and put those
    // numbers here (raise limit is the end you reach with RB, lower limit the end you reach with LB; the ticks may be
    // negative or positive depending on the encoder direction). Cutting power at the end stops the stall against the
    // hard stop, which is what makes the hub trip its over-current protection.
    private static final double RAISE_LIMIT_TICKS = -115.0;   // measured: going up counts NEGATIVE; power up is zeroed at or past this
    private static final double LOWER_LIMIT_TICKS = -5;
    // Stall guard: full power but the arm has not moved STALL_MIN_TICKS for STALL_TIME_S -> power cut until you release
    // the trigger. Only active once the encoder has been seen moving, so a missing encoder cable can't disable shooting.
    private static final double STALL_TIME_S = 3.4;
    private static final int STALL_MIN_TICKS = 5;
    private static final double AUTO_LOWER_DELAY_S = 1.0;   // after a launch (raise) ends, the arm lowers itself after this long
    // Lowering has to stretch the rubber bands, so on a weak battery it is much slower than on a fresh one. The old 2 s
    // time-out (right for the fast raise) cut it off part-way down, which looked like "it can't go down". Lowering gets
    // its own, longer limit; it still ends at the lower limit, on cancel, or when this runs out.
    private static final double LOWER_MAX_RUN_S = 6.0;
    private static final double SHOT_MAX_RUN_S = 2.0;   // a latched raise / lower is cut after this long if nothing else ended it
    private static final double SHOT_LAUNCH1_SIGN = 1.0;     // Blocks: launch1 FORWARD
    private static final double SHOT_LAUNCH2_SIGN = -1.0;    // Blocks: launch2 REVERSE (mirrored); used for the shooting only
    private static final double BATTERY_INTERVAL_S = 0.20;
    private static final double TELEMETRY_INTERVAL_S = 0.20;
    private Drivetrain2 drivetrain;
    private DcMotor intake, launch1, launch2, extension;
    private Servo servo0, servo, servo2, servo3;
    private double servo0Target = Double.NaN, servoTarget = Double.NaN, servo2Target = Double.NaN, servo3Target = Double.NaN;
    private int intakeState;   // 0 off, 1 full intake, 2 intake only; negative = the same one in reverse
    private final DoublePress lbPresses = new DoublePress(), rbPresses = new DoublePress();
    private boolean lbDouble, rbDouble;        // true only in the loop pass where a double press is completed
    private int lbDoubleCount, rbDoubleCount;
    private double lastServoTime;
    private boolean prevPos1, prevPos2, prevPos3;
    private Odometry2 odometry;
    private VoltageSensor voltageSensor;
    private double batteryVoltage = Double.NaN;
    private double filteredVoltage = Double.NaN;
    private double voltageScale = 1.0;
    private boolean validVoltage;
    private boolean started;
    private boolean wasDriving;
    private int launchZero, stallRefTicks, armTicks;
    private double stallSince;
    private boolean encoderSeen, shotCut;
    private double launchAmps, launchVelocity, launchTargetVelocity;
    private int shotMode;   // shotMode: -1 raising, +1 lowering, 0 idle (latched by one press)
    private double shotModeSince, autoLowerAt;
    private double brakeUntil;
    private static final double RELEASE_BRAKE_S = 0.15;   // max time to actively brake after the sticks are released
    private String driveMode = "INIT";
    private final Gamepad currentGamepad = new Gamepad();
    private final Gamepad previousGamepad = new Gamepad();
    private final ElapsedTime clock = new ElapsedTime();
    private double lastBatteryTime = -1.0;
    private double lastTelemetryTime = -1.0;
    private double lastLoopTime;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            voltageSensor = hardwareMap.voltageSensor.iterator().next();
        }
        updateBatteryVoltage(true);
        drivetrain = new Drivetrain2(hardwareMap);
        drivetrain.setMaxWheelPower(MAX_TELEOP_SPEED);   // covers sticks, Y/A navigation and release braking
        drivetrain.setMaxPowerRisePerSecond(DRIVE_RISE_PER_S);   // acceleration limit (TeleOp only)
        intake = mechanism(INTAKE_NAME, DcMotor.ZeroPowerBehavior.BRAKE);
        extension = mechanism(EXTENSION_NAME, DcMotor.ZeroPowerBehavior.BRAKE);   // the extra intake, same as the intake
        if (extension != null) extension.setDirection(DcMotor.Direction.REVERSE);   // mounted the opposite way to the intake
        launch1 = mechanism(LAUNCH1_NAME, DcMotor.ZeroPowerBehavior.FLOAT);   // flywheels coast down
        launch2 = mechanism(LAUNCH2_NAME, DcMotor.ZeroPowerBehavior.FLOAT);
        // Velocity control: the hub regulates each launch motor's speed from its encoder (ticks per second).
        if (launch1 != null) launch1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (launch2 != null) launch2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        servo0 = hardwareMap.tryGet(Servo.class, SERVO0_NAME);   // skipped if not in the configuration
        servo = hardwareMap.tryGet(Servo.class, SERVO_NAME);
        servo2 = hardwareMap.tryGet(Servo.class, SERVO2_NAME);
        servo3 = hardwareMap.tryGet(Servo.class, SERVO3_NAME);
        if (servo2 != null) servo2.setDirection(Servo.Direction.REVERSE);   // servo2 is mounted reversed
        stopDrive();
        odometry = new Odometry2(hardwareMap, drivetrain);
        odometry.init();
        odometry.setBrakeMax(RELEASE_BRAKE_MAX);
        telemetry.setMsTransmissionInterval(200);
        sendTelemetry(true);
    }

    @Override
    public void init_loop() {
        updateBatteryVoltage(false);
        odometry.update();
        odometry.updateReset();
        stopDrive();
        sendTelemetry(false);
    }

    @Override
    public void start() {
        lastLoopTime = clock.seconds();
        if (launch1 != null) launchZero = launch1.getCurrentPosition();   // arm position at start = 0
        started = true;
        driveMode = "IDLE";
        holdServos();
        currentGamepad.copy(gamepad1);
        previousGamepad.copy(currentGamepad);
        stopDrive();
    }

    @Override
    public void loop() {
        previousGamepad.copy(currentGamepad);
        currentGamepad.copy(gamepad1);
        updateBatteryVoltage(false);
        updateMechanisms();
        updateServoPresets();
        odometry.update();
        // Measure after the sensor poll so its latency is included in this step.
        double now = clock.seconds();
        double dt = now - lastLoopTime;
        lastLoopTime = now;
        boolean driving = Math.abs(currentGamepad.left_stick_y) > STICK_DEADBAND
                || Math.abs(currentGamepad.left_stick_x) > STICK_DEADBAND
                || Math.abs(currentGamepad.right_stick_x) > STICK_DEADBAND;

        if (wasDriving && !driving) {                 // sticks just released: stop, don't slide
            brakeUntil = now + RELEASE_BRAKE_S;
            odometry.resetBrake();
        }
        wasDriving = driving;
        if (!driving) drivetrain.resetManualHeadingHold();
        if (driving) odometry.cancelPendingReset();
        if (odometry.isResetting()) {
            odometry.updateReset();
            stopDrive();
            driveMode = "RESETTING";
        } else if (!odometry.canDriveManually()) {
            stopDrive();
            driveMode = "WAITING FOR CALIBRATION";
        } else if (driving) {
            drivetrain.update(currentGamepad, voltageScale,
                    odometry.isReady() ? odometry.getHeadingDeg() : Double.NaN, dt);
            driveMode = "MANUAL / " + drivetrain.getManualAssistStatus();
        } else if (pressed(currentGamepad.back, previousGamepad.back)) {
            odometry.reset();
            stopDrive();
            driveMode = "RESETTING";
        } else {
            boolean braking = now < brakeUntil && odometry.activeBrake(voltageScale);
            if (!braking) { brakeUntil = 0; stopDrive(); }
            driveMode = braking ? "BRAKING" : "IDLE";
        }
        sendTelemetry(false);
    }

    @Override
    public void stop() {
        stopDrive();
        stopMechanisms();
    }

    private void stopDrive() {
        if (drivetrain != null) drivetrain.stop();
    }

    /** The configured motor, or null (with a telemetry note) if it is not in the robot configuration. */
    private DcMotor mechanism(String name, DcMotor.ZeroPowerBehavior zero) {
        DcMotor m = hardwareMap.tryGet(DcMotor.class, name);
        if (m == null) return null;
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(zero);
        m.setPower(0.0);
        return m;
    }

    /**
     * Intake in toggles on A or X. Shooting: press RT = shoot / raise (negative
     * velocity on both launch motors), press RB = lower (positive velocity), always at the motors' maximum regulated velocity. One press starts
     * the move and it keeps going by itself until the arm reaches its limit, stalls, or SHOT_MAX_RUN_S passes; pressing
     * the same button again cancels it. Every loop.
     */
    private void updateMechanisms() {
        // Double-press detection, each bumper on its own.
        double pressTime = clock.seconds();
        boolean lbPressed = pressed(currentGamepad.left_bumper, previousGamepad.left_bumper);
        boolean rbPressed = pressed(currentGamepad.right_bumper, previousGamepad.right_bumper);
        lbDouble = lbPressed && lbPresses.press(pressTime);
        rbDouble = rbPressed && rbPresses.press(pressTime);
        if (lbDouble) lbDoubleCount++;
        if (rbDouble) rbDoubleCount++;
        // Single press: LB = intake only on/off, RB (or LT) = full intake on/off; any single press also stops a reverse.
        // Double press: LB = intake only in REVERSE, RB = full intake in REVERSE.
        if (lbDouble) intakeState = -2;
        else if (lbPressed) intakeState = intakeState < 0 || intakeState == 2 ? 0 : 2;
        if (rbDouble) intakeState = -1;
        else if (rbPressed || triggerPressed(currentGamepad.left_trigger, previousGamepad.left_trigger)) {
            intakeState = intakeState < 0 || intakeState == 1 ? 0 : 1;
        }
        // The intake pauses while the shooter lowers: every amp it draws is voltage the lowering needs on a weak battery.
        setPower(intake, shotMode == 1 ? 0.0 : Integer.signum(intakeState) * INTAKE_POWER);
        setPower(extension, shotMode == 1 || Math.abs(intakeState) != 1 ? 0.0 : Integer.signum(intakeState) * INTAKE_POWER);   // full only
        // One press of RT = shoot / raise. The lower has no button: it only runs automatically after a raise.
        // launch2 is reversed (mirrored motors). The move latches on and stops at the limit / stall / time-out below.
        int prevMode = shotMode;
        if (triggerPressed(currentGamepad.right_trigger, previousGamepad.right_trigger)) { shotMode = shotMode == -1 ? 0 : -1; autoLowerAt = 0.0; }
        // Auto-lower: AUTO_LOWER_DELAY_S after a raise finished by itself, start the lower (a button press cancels it).
        if (autoLowerAt > 0.0 && shotMode == 0 && clock.seconds() >= autoLowerAt) { shotMode = 1; autoLowerAt = 0.0; }
        if (shotMode != prevMode) shotModeSince = clock.seconds();
        boolean shootLower = shotMode == 1;
        boolean shootRaise = shotMode == -1;
        double p = shootRaise ? -SHOT_POWER : shootLower ? SHOT_POWER : 0.0;   // neither held: both motors stop
        armTicks = launch1 != null ? launch1.getCurrentPosition() - launchZero : 0;
        double now = clock.seconds();
        if (p == 0.0) {
            shotCut = false;
            stallRefTicks = armTicks;
            stallSince = now;
        } else {
            // Travel limits: do not drive further into an end that has been reached.
            if (shootRaise && armTicks <= RAISE_LIMIT_TICKS) p = 0.0;   // at the limit: all launch power off at once
            if (shootLower && armTicks >= LOWER_LIMIT_TICKS) p = 0.0;
            // Stall guard: the arm is not moving although full power is applied.
            if (Math.abs(armTicks - stallRefTicks) >= STALL_MIN_TICKS) {
                if (!shotCut) encoderSeen = true;
                stallRefTicks = armTicks;
                stallSince = now;
            } else if (shootRaise && encoderSeen && now - stallSince > STALL_TIME_S) {   // lowering is NOT cut for standing still
                shotCut = true;
            }
            if (shotCut) p = 0.0;
            if (clock.seconds() - shotModeSince > (shootLower ? LOWER_MAX_RUN_S : SHOT_MAX_RUN_S)) p = 0.0;   // safety time-out for a latched move
            if (p == 0.0) {                                                  // limit / stall / time-out: the move is over
                if (shotMode == -1) autoLowerAt = clock.seconds() + AUTO_LOWER_DELAY_S;   // launched: lower itself soon
                shotMode = 0;
            }
        }
        launchAmps = amps(launch1) + amps(launch2);   // for the Driver Station only; nothing limits the power now
        // p is now a FRACTION of the maximum regulated velocity (+-1 = full speed, smaller only in the raise's final approach).
        // The target is the motor's maximum achievable ticks/second, so the hub's velocity controller keeps adding power
        // to hold that speed as the load or battery change (a motor cannot be asked for more than this and still be held).
        setVelocity(launch1, SHOT_LAUNCH1_SIGN * p);
        setVelocity(launch2, SHOT_LAUNCH2_SIGN * p);
        launchVelocity = launch1 instanceof DcMotorEx ? ((DcMotorEx) launch1).getVelocity() : 0.0;   // encoder velocity read (ticks/s)
        launchTargetVelocity = SHOT_LAUNCH1_SIGN * p * maxTicksPerSecond(launch1);
    }

    /**
     * Target speed for this motor in encoder ticks per second: the motor's FREE (no-load) speed times LAUNCH_SPEED_FRACTION.
     * The SDK's "achievable" figure is only about 85% of the free speed, and asking for just that made the arm feel weaker
     * than full power. At 1.0 the target is out of reach under load, so the velocity controller simply runs at full power
     * (as the old open-loop code did) and regulates the speed whenever the motor can actually get there.
     */
    private static double maxTicksPerSecond(DcMotor m) {
        if (m == null) return 0.0;
        return LAUNCH_SPEED_FRACTION * m.getMotorType().getMaxRPM() * m.getMotorType().getTicksPerRev() / 60.0;
    }

    /** Set a velocity as a fraction (-1..1) of the motor's maximum regulated ticks per second. */
    private static void setVelocity(DcMotor m, double fraction) {
        if (m instanceof DcMotorEx) ((DcMotorEx) m).setVelocity(fraction * maxTicksPerSecond(m));
    }

    private static double amps(DcMotor m) {
        return m instanceof DcMotorEx ? ((DcMotorEx) m).getCurrent(CurrentUnit.AMPS) : 0.0;
    }

    /** X / A / B = servo0 + servo presets, hold D-pad up / down = move servo2 + servo3. Runs every loop. */
    private void updateServoPresets() {
        // X / A / B: one press sends servo0 and servo to their preset together.
        boolean p1 = currentGamepad.x, p2 = currentGamepad.a, p3 = currentGamepad.b;
        if (p1 && !prevPos1) { servo0Target = PRESET_X_SERVO0; servoTarget = PRESET_X_SERVO; }
        if (p2 && !prevPos2) { servo0Target = PRESET_A_SERVO0; servoTarget = PRESET_A_SERVO; }
        if (p3 && !prevPos3) { servo0Target = PRESET_B_SERVO0; servoTarget = PRESET_B_SERVO; }
        prevPos1 = p1; prevPos2 = p2; prevPos3 = p3;
        // D-pad up / down HELD: move servo2 + servo3 continuously at SERVO_RATE_PER_S, stop on release. Both stay within 0..1.
        double servoNow = clock.seconds(), servoDt = Math.min(servoNow - lastServoTime, 0.05);
        lastServoTime = servoNow;
        int direction = currentGamepad.dpad_up ? 1 : currentGamepad.dpad_down ? -1 : 0;
        if (direction != 0) {
            if (Double.isNaN(servo2Target)) servo2Target = DPAD_START_SERVO2;
            servo2Target = Range.clip(servo2Target + direction * SERVO_RATE_PER_S * servoDt, SERVO3_BELOW, 1.0);
            servo3Target = servo2Target - SERVO3_BELOW;
        }
        holdServos();
    }

    private static String servoText(Servo s) {
        return s == null ? "NOT IN CONFIG" : String.format("%.2f", s.getPosition());
    }

    /** Keep telling each servo where to be, every loop (repeating the same position is harmless and survives a brown-out). */
    private void holdServos() {
        if (servo0 != null && !Double.isNaN(servo0Target)) servo0.setPosition(servo0Target);
        if (servo != null && !Double.isNaN(servoTarget)) servo.setPosition(servoTarget);
        if (servo2 != null && !Double.isNaN(servo2Target)) servo2.setPosition(servo2Target);
        if (servo3 != null && !Double.isNaN(servo3Target)) servo3.setPosition(servo3Target);
    }

    private void stopMechanisms() {
        setPower(extension, 0.0);
        intakeState = 0;
        setPower(intake, 0.0);
        setVelocity(launch1, 0.0);
        setVelocity(launch2, 0.0);
    }

    private static void setPower(DcMotor m, double power) {
        if (m != null) m.setPower(power);
    }

    /** Remembers one button's last press; call press() on each new press. */
    private static final class DoublePress {
        private double last = Double.NEGATIVE_INFINITY;
        /** True if this press completes a double press. A completed pair is used up, so a third press starts a new one. */
        boolean press(double now) {
            boolean isDouble = now - last <= DOUBLE_PRESS_S;
            last = isDouble ? Double.NEGATIVE_INFINITY : now;
            return isDouble;
        }
    }

    private static boolean triggerPressed(float now, float before) {
        return now > TRIGGER_PRESSED && before <= TRIGGER_PRESSED;
    }

    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }

    private void updateBatteryVoltage(boolean force) {
        double now = clock.seconds();
        if (!force && now - lastBatteryTime < BATTERY_INTERVAL_S) return;
        lastBatteryTime = now;
        try {
            batteryVoltage = voltageSensor == null ? Double.NaN : voltageSensor.getVoltage();
        } catch (RuntimeException ex) {
            batteryVoltage = Double.NaN;
        }
        validVoltage = !Double.isNaN(batteryVoltage) && !Double.isInfinite(batteryVoltage)
                && batteryVoltage >= MIN_VALID_VOLTAGE && batteryVoltage <= MAX_VALID_VOLTAGE;
        if (!validVoltage) {
            filteredVoltage = Double.NaN;
            voltageScale = 1.0;
            return;
        }
        filteredVoltage = Double.isNaN(filteredVoltage) ? batteryVoltage
                : 0.75 * filteredVoltage + 0.25 * batteryVoltage;
        voltageScale = Range.clip(NOMINAL_VOLTAGE / filteredVoltage,
                MIN_VOLTAGE_SCALE, MAX_VOLTAGE_SCALE);
    }

    private void sendTelemetry(boolean force) {
        double now = clock.seconds();
        if (!force && now - lastTelemetryTime < TELEMETRY_INTERVAL_S) return;
        lastTelemetryTime = now;

        telemetry.clearAll();
        telemetry.addData("Mode", !started ? "INIT / KEEP STILL" : driveMode);
        telemetry.addData("Pinpoint", "%s / %s", odometry.getStatus(),
                odometry.isReady() ? "READY" : "NOT READY");
        if (validVoltage) telemetry.addData("Battery", "%.1f V", batteryVoltage);
        else telemetry.addData("Battery", "Unavailable / compensation off");
        telemetry.addData("Pose", "X %.2f in  Y %.2f in  H %.1f deg (0-360)",
                odometry.getX(), odometry.getY(), odometry.getHeadingDeg());
        telemetry.addData("Last action", odometry.getLastResult());
        telemetry.addData("Double presses", "LB %d / RB %d", lbDoubleCount, rbDoubleCount);
        telemetry.addData("Extension", extension == null ? "NOT IN CONFIG" : String.format("%.2f power, %d ticks",
                extension.getPower(), extension.getCurrentPosition()));
        telemetry.addData("Servos", "servo0 %s / servo %s / servo2 %s / servo3 %s", servoText(servo0), servoText(servo), servoText(servo2), servoText(servo3));
        telemetry.addData("Launch motors", "%.1f A   velocity %.0f / target %.0f ticks/s", launchAmps, launchVelocity, launchTargetVelocity);
        telemetry.addData("Arm ticks", "%d  (limits raise %s / lower %s)  %s", armTicks,
                Double.isNaN(RAISE_LIMIT_TICKS) ? "off" : String.format("%.0f", RAISE_LIMIT_TICKS),
                Double.isNaN(LOWER_LIMIT_TICKS) ? "off" : String.format("%.0f", LOWER_LIMIT_TICKS),
                shotCut ? "STALL CUT" : "");
        telemetry.update();
    }
}
