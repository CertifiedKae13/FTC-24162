package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Kaeden's first tip, then a second tip (and a third with a partner), then park. The same auto for red and blue: the field is
 * the same turned 180 degrees, and every position is measured from the robot's own start spot.
 *
 * PLACE THE ROBOT the same way as for ShootIntakeShootRedAuto / BlueAuto: hopper end touching the wall, intake facing our hive,
 * centred on it. The paths assume that spot, so put it in the same place every time.
 *
 *  1. First tip, two ways:
 *       WALL start (default): shoot all 4 from the starting spot with more power (WALL_SHOT_VOLTS), no drive first.
 *       DRIVE UP start: ShootThenForwardAuto's own sequence with its own numbers (servo4, wait, forward, wait, shoot).
 *         Tune it there; this auto follows, except that the battery is evened out (MATCH_VOLTS).
 *     ShooterArm brings the arm down like TeleOp does, and the drive to the corner replaces the strafe.
 *  2. Pick up 4 (corner, or the side-wall flower) and shoot them into the far cell.
 *  3. Pick up 4 from the far flower, then
 *       SOLO mode:    shoot them into the far cell too: 8 pollen        -> tip 2 (48 points with leave and park)
 *       PARTNER mode: shoot them into the near cell                     -> tip 3 (68 points)
 *  4. Park in the loading zone. It parks early if the clock says there is no time for the next step.
 *
 * PARTNER mode only works if the partner puts 4 in the far cell after tip 1 (makes tip 2) and 4 in the near cell after tip 2.
 *
 * INIT, gamepad 1: D-pad down = SOLO, up = PARTNER, left = corner first, right = side-wall flower first.
 *                  Y = WALL start, A = DRIVE UP start, right / left bumper = wall shot stronger / softer.
 *
 * Coordinates are for RED: inches from the field centre, +X toward blue, +Y away from the audience, heading 0 = +X, CCW.
 * p() turns them 180 degrees into the blue frame, which is the version tested on the robot. The robot's position is the
 * point midway between its four wheels.
 */
@Autonomous(name = "48 point auton", group = "Competition")
public class FortyEightPointAuto extends LinearOpMode {
    // ===== TUNE THESE AT THE FIELD =====
    /** Shooting distance: intake front to the floor point under the raised cell's lower lip (Rishaan's tape: 23 5/8). */
    static final double SHOOT_GAP_IN = 23.625;
    /** The first drive and every shot act as if the battery were at this voltage: the run that tipped was at about 11 V
     *  (Rishaan). Fuller batteries get less power; below it they run at full power and come up short. Lower = softer shot. */
    static final double MATCH_VOLTS = 12.0;
    /** WALL start: the shot acts as if the battery were at this voltage. It has to carry ~12 in further than MATCH_VOLTS does.
     *  First guess, from the arc; tune it with the bumpers at INIT, then write the number that works here. The battery
     *  must be at least this full. */
    static final double WALL_SHOT_VOLTS = 12.5;
    static final double WALL_SHOT_STEP = 0.25;

    static final double CORNER_SIDE_GAP_IN = 0.6;     // gap to the side wall when the drive to the corner ends
    static final double CORNER_PRESS_IN = -2.0;       // that drive aims this far past the wall (negative = short); the push does the rest
    /** Facing in the corner after a WALL start: 270 = square to the wall the pollen touch. The rollers are ~3.5 in narrower
     *  than the robot on each side, so the pollen in the very corner holds the robot's right side off the wall; turned 10
     *  degrees less, the left side still gets in to the others. */
    static final double CORNER_FACING_DEG = 260.0;
    static final double FLOWER_PRESS_IN = 0.5;
    // Three bites. Pressed against the wall the pollen are pinned and the rollers can't lift them; they only climb once the
    // robot eases off (first PR 4 run). So: push, ease back slowly, push again. On the first PR 5 run the first bite got three;
    // the last one sat ~3.9 in from the side wall, just outside the rollers, because the second bite stood 1 in off that wall.
    // Now the second and third bites press against the side wall.
    static final double CORNER_PUSH_S = 0.5;          // first push, whatever the odometry says
    static final double CORNER_REPUSH_S = 1.3;        // the later pushes, including the ~0.8 s to get back in
    static final double CORNER_WALL_GAP_IN = 0.3;     // gap to the side wall when lining up for them; the side push closes it
    static final double CORNER_THIRD_FACING_DEG = 265.0;   // third bite, turned a little toward the side wall so the rollers sit closer to it
    static final double CORNER_THIRD_BY_S = 9.5;      // skip the third bite after this time, so tip 2 and parking still fit
    static final double CORNER_BACK_IN = 6.0;         // aim of the ease back after a push; it goes on ~1.5 in before that
    static final double CORNER_LEAVE_IPS = 12.0;      // and how fast: quicker than this can pull the pollen out of the rollers
    static final double CORNER_PUSH_POWER = 0.3;      // forward power of that push
    static final double CORNER_SIDE_POWER = 0.15;     // and toward the side wall, to reach the pollen nearest the corner
    /** The intake keeps spinning this long into the drive to the shot (at the latest until the shot). On the first PR 3 run it
     *  stopped after 0.7 s with three pollen still under the bottom roller, and they fell out right then. */
    static final double INTAKE_WHILE_LEAVING_S = 3.0;
    static final double FLOWER_ARM_UP_S = 0.7;        // the flower arm lifts this long after leaving
    static final double FLOWER_INTAKE_S = 1.7;        // intake time once against a flower, SOLO
    static final double FLOWER_INTAKE_PARTNER_S = 1.2;   // PARTNER has less time

    // ===== SPEEDS (inches per second). The robot's own top speed is about 52 forward, 37 sideways =====
    static final double DRIVE_SPEED_IPS = 48.0;       // between stops, turns included; lower it if the robot slides or misses its spots
    static final double WALL_SPEED_IPS = 20.0;        // the last bit into the wall or a flower

    static final double AIM_S = 0.5;                  // stand still this long before each later shot

    // ===== Robot, from the 3D model of the robot video (about 2% off) =====
    static final double FRONT_IN = 10.4;              // wheel midpoint to intake front
    static final double BACK_IN = 7.3;                // wheel midpoint to hopper end
    static final double HALF_WIDTH_IN = 8.8;

    // ===== Field =====
    static final double WALL = 72.0;
    static final double HIVE_X = -12.75;
    static final double LIP_FROM_WALL_IN = 53.5;      // wall to the raised cell's lower lip, from Rishaan's photo (+-1)
    static final double FLOWER_FACE_IN = 64.4;        // field centre to a flower's front face
    static final double FLOWER_ALONG_IN = 23.4;       // flower's offset along its wall
    static final double LANE_X = -40.0;               // the clear lane between the hive frame and the side wall

    // ===== Mechanisms =====
    static final double SHOT_POWER = ShootThenForwardAuto.SHOT_POWER, SHOT_SECONDS = ShootThenForwardAuto.SHOT_SECONDS;
    static final double INTAKE_POWER = 1.0;
    static final double ARM_UP_SERVO0 = 0.0, ARM_UP_SERVO = 1.0;            // MainTeleOP2 preset X
    static final double ARM_FLOWER_SERVO0 = 0.26, ARM_FLOWER_SERVO = 0.70;  // MainTeleOP2 preset B

    // ===== Clock =====
    static final double AUTO_S = 30.0;
    static final double SPARE_S = 0.7;                // aim to be finished this long before the end
    static final double PARK_FROM_FAR_S = 2.4;        // far shooting spot -> loading zone
    static final double ROUND_TO_NEAR_S = 10.0;       // far cell -> far flower -> near cell, shot fired
    static final double ROUND_TO_FAR_S = 8.0;         // far cell -> far flower -> far cell, shot fired

    // ===== Arrival =====
    static final double ARRIVE_IN = 1.0, ARRIVE_DEG = 2.0, ARRIVE_IPS = 3.0;
    static final double PICKUP_ARRIVE_IN = 1.5, PICKUP_ARRIVE_DEG = 5.0;   // close enough to start the push / the intake time; it keeps moving in
    static final double SHOT_ARRIVE_IN = 0.5, SHOT_ARRIVE_DEG = 1.0;   // tighter before a shot
    static final double SETTLE_MAX_S = 0.6;           // after the path ends, wait at most this long to be exactly on the spot
    static final double LOST_IN = 6.0;                // further off than this after a move = something is wrong, stop
    static final double MOVE_MAX_S = 6.0;
    static final double BLOCKED_IN = 3.0, BLOCKED_S = 0.3;   // this close and not moving for this long = up against something, go on

    private static final double NORTH = Math.toRadians(90), WEST = Math.toRadians(180), SOUTH = Math.toRadians(270);

    private static final double SHOOT_Y = WALL - LIP_FROM_WALL_IN + SHOOT_GAP_IN + FRONT_IN;

    // Poses, filled in at INIT by p()
    private Pose start, near, far, aboveCorner, corner, sideFlower, farFlower, park;

    private Follower follower;
    private Drivetrain2 timedDrive;               // only for the first tip; Pedro drives everything after it
    private VoltageSensor voltageSensor;
    private Launcher launcher;                    // throws; the arm brings it back down
    private ShooterArm arm;
    private DcMotor intake, extension;
    private Servo servo0, servo;
    private boolean intakeOn;
    private boolean partner = false, cornerFirst = true, wallStart = true, bumperHeld;
    private double wallShotVolts = WALL_SHOT_VOLTS, cornerHeading;
    private final ElapsedTime clock = new ElapsedTime();
    private String step = "INIT", problem = "", firstShot = "";
    private double batteryVolts = Double.NaN;

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        launcher = new Launcher(hardwareMap);
        arm = new ShooterArm(hardwareMap);
        intake = motor("intake");
        extension = motor("extension");
        if (extension != null) extension.setDirection(DcMotor.Direction.REVERSE);   // mounted the opposite way, as in TeleOp
        servo0 = hardwareMap.tryGet(Servo.class, "servo0");
        servo = hardwareMap.tryGet(Servo.class, "servo");
        if (hardwareMap.voltageSensor.iterator().hasNext()) voltageSensor = hardwareMap.voltageSensor.iterator().next();

        start = p(HIVE_X, -WALL + BACK_IN, NORTH);
        near = p(HIVE_X, -SHOOT_Y, NORTH);
        far = p(HIVE_X, SHOOT_Y, SOUTH);
        sideFlower = p(-FLOWER_FACE_IN + FRONT_IN - FLOWER_PRESS_IN, -FLOWER_ALONG_IN, WEST);
        farFlower = p(-FLOWER_ALONG_IN, FLOWER_FACE_IN - FRONT_IN + FLOWER_PRESS_IN, NORTH);
        park = p(-56.0, 35.5, NORTH);

        telemetry.addLine("Calibrating: KEEP THE ROBOT STILL");
        telemetry.update();
        follower = Constants.create(hardwareMap);
        timedDrive = new Drivetrain2(hardwareMap);   // after Pedro, so the first tip brakes exactly as in ShootThenForwardAuto
        follower.setPose(start);

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_up) partner = true;
            if (gamepad1.dpad_down) partner = false;
            if (gamepad1.dpad_left) cornerFirst = true;
            if (gamepad1.dpad_right) cornerFirst = false;
            if (gamepad1.y) wallStart = true;
            if (gamepad1.a) wallStart = false;
            boolean stronger = gamepad1.right_bumper, softer = gamepad1.left_bumper;
            if (!bumperHeld && stronger != softer) wallShotVolts += stronger ? WALL_SHOT_STEP : -WALL_SHOT_STEP;
            bumperHeld = stronger || softer;
            timedDrive.stop();
            follower.localizer.update();
            telemetry.addData("Alliance", "red or blue, same start spot on your own side");
            telemetry.addData("Mode (D-pad up/down)", partner ? "PARTNER: 3 tips" : "SOLO: 2 tips");
            telemetry.addData("First pickup (D-pad left/right)", cornerFirst ? "CORNER" : "SIDE FLOWER");
            telemetry.addData("First shot (Y/A)", wallStart ? "FROM THE WALL" : "DRIVE UP, then shoot");
            if (wallStart) {
                double v = volts();
                telemetry.addData("Wall shot power (bumpers)", "%.2f V, battery %.1f V%s", wallShotVolts, v,
                        v < wallShotVolts ? "  BATTERY TOO LOW, will fall short" : "");
            }
            telemetry.addData("Pose", follower.pose());
            telemetry.update();
        }
        if (isStopRequested()) return;

        placeCorner(wallStart ? Math.toRadians(CORNER_FACING_DEG) : SOUTH);

        clock.reset();
        follower.setPose(start);                  // discard any drift from INIT
        try {
            firstTip();
            if (opModeIsActive()) runRoutine();
            while (opModeIsActive()) {            // hold the parked position; keeps telemetry on screen
                arm.lowerIfStillUp();             // TeleOp must not start with the arm up
                tick();
            }
        } finally {
            follower.stop();
            follower.drivetrain.stop();
            arm.release();
            launcher.stop();
            setIntake(false);
            applyIntake();
        }
    }

    /** The corner pose for a red heading, from where the robot's front corners end up at that angle. */
    private void placeCorner(double heading) {
        cornerHeading = heading;
        double x = cornerX(heading, CORNER_SIDE_GAP_IN);
        corner = p(x, cornerY(heading, -CORNER_PRESS_IN), heading);
        aboveCorner = p(x + 1, -51, heading);
    }

    private Pose besideWall(double heading) {
        return p(cornerX(heading, CORNER_WALL_GAP_IN), cornerY(heading, CORNER_BACK_IN), heading);
    }

    /** Red x with the robot's front right corner `gap` in from the side wall; y with its front left corner `gap` in from the wall the pollen touch. */
    private static double cornerX(double heading, double gap) {
        return -WALL + FRONT_IN * Math.abs(Math.cos(heading)) + HALF_WIDTH_IN * Math.abs(Math.sin(heading)) + gap;
    }

    private static double cornerY(double heading, double gap) {
        return -WALL + FRONT_IN * Math.abs(Math.sin(heading)) + HALF_WIDTH_IN * Math.abs(Math.cos(heading)) + gap;
    }

    /**
     * WALL start: shoot from where the robot stands. DRIVE UP start: ShootThenForwardAuto's sequence up to and including the
     * shot, step for step and with its constants. Both matched to one battery voltage.
     */
    private void firstTip() {
        step = "tip 1";
        Servo servo4 = hardwareMap.tryGet(Servo.class, "servo4");
        if (servo4 != null) {
            if (servo4 instanceof ServoImplEx) ((ServoImplEx) servo4).setPwmEnable();
            servo4.setPosition(ShootThenForwardAuto.SERVO4_START_POSITION
                    + ShootThenForwardAuto.SERVO4_MOVE_DEG / ShootThenForwardAuto.SERVO4_RANGE_DEG);
        }
        if (!wallStart) {   // WALL start shoots right away, while servo4 is still turning
            timed(0.0, ShootThenForwardAuto.SERVO4_DELAY_SECONDS);
            timed(matched(ShootThenForwardAuto.FORWARD_POWER), ShootThenForwardAuto.FORWARD_SECONDS);
            timed(0.0, ShootThenForwardAuto.SHOOT_DELAY_SECONDS);
        }
        if (!opModeIsActive()) return;
        Pose at = follower.pose();
        firstShot = String.format("%.1f in", Math.abs(at.y()) - FRONT_IN - (WALL - LIP_FROM_WALL_IN));
        launcher.fire(matched(SHOT_POWER, wallStart ? wallShotVolts : MATCH_VOLTS), SHOT_SECONDS);
        waitForLauncher();
        arm.lower();
        while (opModeIsActive() && arm.isBusy()) {
            arm.update();
            timed(0.0, 0.02);
        }

        // Hand the motors to Pedro, which was tuned with them coasting at zero power.
        for (String name : new String[]{"frontLeft", "frontRight", "backLeft", "backRight"})
            hardwareMap.get(DcMotor.class, name).setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    /** Drive straight at `power` for `seconds` (0 = stand still), then stop. Pedro only watches the position. */
    private void timed(double power, double seconds) {
        double t0 = clock.seconds();
        while (opModeIsActive() && clock.seconds() - t0 < seconds) {
            if (power == 0.0) timedDrive.stop();
            else timedDrive.drive(power, 0.0, 0.0, 1.0);
            follower.localizer.update();
            idle();
        }
        timedDrive.stop();
    }

    private void waitForLauncher() {
        while (opModeIsActive() && launcher.isRunning()) {
            launcher.update();
            timed(0.0, 0.02);
        }
        launcher.stop();
    }

    /**
     * Power that acts like `power` on a MATCH_VOLTS battery. Read it while standing still: under load the voltage sags, and
     * the battery of the run being matched sagged as well.
     */
    private double matched(double power) { return matched(power, MATCH_VOLTS); }

    private double matched(double power, double toVolts) {
        double v = volts();
        batteryVolts = v;
        return v > toVolts && v < 16.8 ? power * toVolts / v : power;
    }

    private double volts() { return voltageSensor == null ? Double.NaN : voltageSensor.getVoltage(); }

    private void runRoutine() {
        // Start from where the timed move really left the robot.
        Pose shotFrom = follower.pose();
        step = cornerFirst ? "corner pickup" : "side flower pickup";
        if (!pickUp(cornerFirst ? toCorner(shotFrom) : toSideFlower(shotFrom), !cornerFirst, cornerFirst ? 0.0 : flowerSeconds())) return;
        if (cornerFirst && !pickUpCorner()) return;
        step = "far cell";
        if (!go(cornerFirst ? cornerToFar(follower.pose()) : sideFlowerToFar(), To.SHOOT)) return;
        shoot();

        if (timeLeft() < (partner ? ROUND_TO_NEAR_S : ROUND_TO_FAR_S + PARK_FROM_FAR_S)) {
            park(false);
            return;
        }
        step = "far flower pickup";
        if (!pickUp(toFarFlower(), true, flowerSeconds())) return;
        step = partner ? "tip 3" : "tip 2";
        // A tip is worth 20 and parking 5, so this shot is taken even if it leaves no time to park.
        if (!go(partner ? farFlowerToNear() : farFlowerToFar(), To.SHOOT)) return;
        throwAll();
        park(partner);                            // park first, then lower the arm there
        arm.lower();
    }

    // ===== Paths. Coordinates are red; p() turns them =====

    /** Turn left through west on the way, so the intake never swings toward the hive or across the centre line. */
    private Path toCorner(Pose from) {
        Path drive = wallStart
                // The hopper is on the wall and the corners need 13.6 in to swing: pull away from the wall first, then turn.
                ? curve(from, p(-14, -46, NORTH), p(-36, -46, NORTH), aboveCorner).heading(sweep(NORTH, cornerHeading, 0.2, 0.85))
                : line(from, aboveCorner).heading(sweep(NORTH, cornerHeading, 0.1, 0.75));
        return path(drive, slowly(line(aboveCorner, corner).constant(h(cornerHeading))));
    }

    private Path toSideFlower(Pose from) {
        Pose facing = p(-44, -FLOWER_ALONG_IN, WEST);
        return path(line(from, facing).heading(sweep(NORTH, WEST, 0.1, 0.8)), slowly(line(facing, sideFlower).constant(h(WEST))));
    }

    /** Back up our side of the field. The robot already faces the right way for the far shot. */
    private Path cornerToFar(Pose from) {
        Pose lane = p(LANE_X, -8, SOUTH);
        Pose clear = p(-WALL + HALF_WIDTH_IN + 1.0, -WALL + FRONT_IN + CORNER_BACK_IN, SOUTH);
        return path(at(CORNER_LEAVE_IPS, line(from, clear).heading(sweep(cornerHeading, SOUTH, 0.0, 0.8))),
                curve(clear, p(-59, -42, SOUTH), p(LANE_X, -34, SOUTH), lane).constant(h(SOUTH)), laneToFar(lane));
    }

    private Path sideFlowerToFar() {
        Pose lane = p(LANE_X, -8, SOUTH);
        return path(curve(sideFlower, p(-44, -FLOWER_ALONG_IN, WEST), p(LANE_X, -20, WEST), lane).heading(sweep(WEST, SOUTH, 0.2, 0.9)),
                laneToFar(lane));
    }

    private Path laneToFar(Pose lane) {
        Pose laneOut = p(LANE_X, 24, SOUTH);
        return path(line(lane, laneOut).constant(h(SOUTH)), curve(laneOut, p(LANE_X, SHOOT_Y, SOUTH), far).constant(h(SOUTH)));
    }

    /** Back away from the hive while turning right through west, then straight into the flower. */
    private Path toFarFlower() {
        Pose facing = p(-FLOWER_ALONG_IN, 45, NORTH);
        return path(line(far, facing).heading(sweep(SOUTH, NORTH, 0.0, 0.9)), slowly(line(facing, farFlower).constant(h(NORTH))));
    }

    private Path farFlowerToFar() {
        Pose clear = p(-20, 45, WEST);
        return path(line(farFlower, clear).heading(sweep(NORTH, WEST, 0.3, 1.0)), line(clear, far).heading(sweep(WEST, SOUTH, 0.0, 0.8)));
    }

    private Path farFlowerToNear() {
        Pose laneIn = p(LANE_X, 20, NORTH), laneOut = p(LANE_X, -24, NORTH);
        return path(
                curve(farFlower, p(-FLOWER_ALONG_IN, 42, NORTH), p(LANE_X, 44, NORTH), laneIn).constant(h(NORTH)),
                line(laneIn, laneOut).constant(h(NORTH)),
                curve(laneOut, p(LANE_X, -SHOOT_Y, NORTH), near).constant(h(NORTH)));
    }

    private Path nearToPark() {
        Pose laneIn = p(LANE_X, -26, NORTH), laneOut = p(LANE_X, 8, NORTH);
        return path(curve(near, p(LANE_X, -SHOOT_Y, NORTH), laneIn).constant(h(NORTH)), line(laneIn, laneOut).constant(h(NORTH)),
                line(laneOut, park).constant(h(NORTH)));
    }

    private Path farToPark() { return line(far, park).constant(h(SOUTH)); }

    private static Path slowly(Path path) { return at(WALL_SPEED_IPS, path); }

    private static Path at(double inchesPerSecond, Path path) {
        return path.with(Constants.foresightConfig.maxVelocityConstraint.at(inchesPerSecond));
    }

    /** A red pose, turned 180 degrees about the field centre. */
    private Pose p(double x, double y, double heading) {
        return new Pose(-x, -y, h(heading));
    }

    private double h(double redHeading) { return redHeading + Math.PI; }

    /** Heading goes from a to b (plain difference, so the sign picks the turn direction) between two points of the path. */
    private Interpolator sweep(double redA, double redB, double fromT, double toT) {
        double a = h(redA), b = h(redB);
        return (curve, t) -> a + (b - a) * Math.max(0, Math.min(1, (t - fromT) / (toT - fromT)));
    }

    // ===== Steps =====

    /** What a drive is for: it decides how exactly the robot must arrive. */
    private enum To { PICK_UP, SHOOT, PARK }

    private void park(boolean fromNear) {
        step = "park";
        setIntake(false);
        flowerArm(false);
        go(fromNear ? nearToPark() : farToPark(), To.PARK);
        step = "done";
    }

    private double timeLeft() { return AUTO_S - SPARE_S - clock.seconds(); }

    private double flowerSeconds() { return partner ? FLOWER_INTAKE_PARTNER_S : FLOWER_INTAKE_S; }

    private boolean pickUp(Path p, boolean flower, double seconds) {
        setIntake(true);
        flowerArm(flower);
        if (!go(p, To.PICK_UP)) return false;
        double until = clock.seconds() + seconds;
        while (opModeIsActive() && clock.seconds() < until) tick();
        return opModeIsActive();
    }

    private boolean pickUpCorner() {
        pushIntoCorner(CORNER_PUSH_S);
        if (!biteAgain(SOUTH)) return false;
        return partner || clock.seconds() > CORNER_THIRD_BY_S || biteAgain(Math.toRadians(CORNER_THIRD_FACING_DEG));
    }

    /** Ease back so the rollers can lift what they hold, line up beside the side wall facing `heading`, push in again. */
    private boolean biteAgain(double heading) {
        Pose lineUp = besideWall(heading);
        Path back = line(follower.pose(), lineUp).heading(sweep(cornerHeading, heading, 0.0, 0.8));
        cornerHeading = heading;
        if (!go(at(CORNER_LEAVE_IPS, back), To.PICK_UP)) return false;
        pushIntoCorner(CORNER_REPUSH_S);
        return opModeIsActive();
    }

    /**
     * On the first robot run the robot stopped about one pollen short of the wall, with the rollers just touching. So the last
     * bit is a push by power, not by position. The corner is on the robot's right.
     */
    private void pushIntoCorner(double seconds) {
        double until = clock.seconds() + seconds;
        follower.manual(matched(CORNER_PUSH_POWER), -matched(CORNER_SIDE_POWER), 0.0);
        while (opModeIsActive() && clock.seconds() < until) tick();
    }

    /**
     * Shoot and stay there until the arm is down. Lowering takes the whole battery: on the second robot run the arm stayed up
     * when it had to share it with the drive to the loading zone.
     */
    private void shoot() {
        throwAll();
        arm.lower();
        while (opModeIsActive() && arm.isBusy()) tick();
    }

    /** Stand still, then throw. The arm stays up. */
    private void throwAll() {
        setIntake(false);
        flowerArm(false);
        double until = clock.seconds() + AIM_S;
        while (opModeIsActive() && clock.seconds() < until) tick();
        arm.release();
        launcher.fire(matched(SHOT_POWER), SHOT_SECONDS);
        while (opModeIsActive() && launcher.isRunning()) tick();
    }

    /**
     * Follow a path and settle on its end. SHOOT also stops the intake on the way and settles closer; PICK_UP does not
     * wait to settle, because the pushing and the intake time come next. False = stop the routine: STOP was pressed, the odometry
     * failed, or the robot ended up far from where it should be.
     */
    private boolean go(Path path, To to) {
        boolean toShoot = to == To.SHOOT;
        Pose end = path.endPose();
        double t0 = clock.seconds(), endedAt = -1, movedAt = t0;
        follower.follow(at(DRIVE_SPEED_IPS, path));
        while (opModeIsActive()) {
            tick();
            double now = clock.seconds();
            if (toShoot && now - t0 > FLOWER_ARM_UP_S) flowerArm(false);
            if (toShoot && now - t0 > INTAKE_WHILE_LEAVING_S) setIntake(false);
            Pose at = follower.pose();
            if (Double.isNaN(at.x()) || Double.isNaN(at.y()) || Double.isNaN(at.heading())) return fail("odometry gave no position");
            double off = at.distance(end);
            double turnOff = Math.abs(Math.toDegrees(Math.IEEEremainder(at.heading() - end.heading(), 2 * Math.PI)));
            double speed = follower.velocity().toVector2D().magnitude();
            if (speed > 1.0 || off > BLOCKED_IN) movedAt = now;
            if (now - movedAt > BLOCKED_S && turnOff < 10) return true;
            if (to == To.PICK_UP && off < PICKUP_ARRIVE_IN && turnOff < PICKUP_ARRIVE_DEG) return true;
            if (!follower.following()) {
                if (endedAt < 0) endedAt = now;
                boolean settled = off < (toShoot ? SHOT_ARRIVE_IN : ARRIVE_IN)
                        && turnOff < (toShoot ? SHOT_ARRIVE_DEG : ARRIVE_DEG) && speed < ARRIVE_IPS;
                if (settled) return true;
            }
            if ((endedAt >= 0 && now - endedAt > SETTLE_MAX_S) || now - t0 > MOVE_MAX_S) {
                if (off > LOST_IN) return fail(String.format("%.0f in off target", off));
                follower.hold(end);
                return true;
            }
        }
        return false;
    }

    private boolean fail(String why) {
        problem = step + ": " + why;
        follower.stop();
        setIntake(false);
        return false;
    }

    /** One pass of everything that must keep running: odometry + driving, launcher, intake, telemetry. */
    private void tick() {
        follower.update();
        launcher.update();
        arm.update();
        applyIntake();
        telemetry.addData("Step", "%s   %.1f s", step, clock.seconds());
        telemetry.addData("Pose", follower.pose());
        telemetry.addData("Battery before the last shot", "%.1f V", batteryVolts);
        telemetry.addData("Shooter arm", arm.status());
        telemetry.addData("First shot was from", firstShot + " (other shots: " + SHOOT_GAP_IN + ")");
        if (!problem.isEmpty()) telemetry.addData("STOPPED", problem);
        telemetry.update();
    }

    private void setIntake(boolean on) { intakeOn = on; }

    /** The intake pauses while the shooter runs, as in TeleOp: lowering needs the battery. */
    private void applyIntake() {
        double power = intakeOn && !launcher.isRunning() && !arm.isLowering() ? INTAKE_POWER : 0.0;
        if (intake != null) intake.setPower(power);
        if (extension != null) extension.setPower(power);
    }

    private void flowerArm(boolean down) {
        if (servo0 != null) servo0.setPosition(down ? ARM_FLOWER_SERVO0 : ARM_UP_SERVO0);
        if (servo != null) servo.setPosition(down ? ARM_FLOWER_SERVO : ARM_UP_SERVO);
    }

    private DcMotor motor(String name) {
        DcMotor m = hardwareMap.tryGet(DcMotor.class, name);   // skipped if it is not in the configuration
        if (m != null) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }
}
