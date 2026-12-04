package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

/**
 * Try launch powers and durations without editing code. Uses the same Launcher as the robot.
 *   D-pad up/down  = power +-0.05      D-pad right/left = duration +-0.1 s
 *   Right / left bumper = power +0.01 / -0.01 (fine)
 *   A = LAUNCH (negative power, ramped, for that time, then cut and float)
 *   X = LOWER  (positive power, ramped, for that time, then float)      B = stop now
 * Launch 1 and launch 2 work together (opposite direction settings, mirrored motors). If the catapult swings the
 * wrong way, flip BOTH flags in Launcher (LAUNCH1_REVERSED / LAUNCH2_REVERSED). The robot never drives.
 */
@TeleOp(name = "Launch Power Test", group = "Tools")
public class LaunchPowerTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Launcher launcher = new Launcher(hardwareMap);
        double power = 1.0, seconds;
        boolean pu = false, pd = false, pl = false, pr = false, plb = false, prb = false, pa = false, px = false;
        seconds = Launcher.LAUNCH_SECONDS;

        telemetry.addData("Launcher", launcher.hasHardware() ? "launch1 + launch2 found" : "MISSING launch1/launch2");
        telemetry.update();
        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.dpad_up && !pu) power += 0.05;
            if (gamepad1.dpad_down && !pd) power -= 0.05;
            if (gamepad1.right_bumper && !prb) power += 0.01;
            if (gamepad1.left_bumper && !plb) power -= 0.01;
            if (gamepad1.dpad_right && !pr) seconds += 0.1;
            if (gamepad1.dpad_left && !pl) seconds -= 0.1;
            power = Range.clip(Math.round(power * 100) / 100.0, 0.0, 1.0);
            seconds = Range.clip(Math.round(seconds * 10) / 10.0, 0.1, 10.0);
            if (gamepad1.a && !pa) launcher.fire(power, seconds);
            if (gamepad1.x && !px) launcher.lower(power, seconds);
            if (gamepad1.b) launcher.stop();
            pu = gamepad1.dpad_up; pd = gamepad1.dpad_down; pl = gamepad1.dpad_left; pr = gamepad1.dpad_right;
            plb = gamepad1.left_bumper; prb = gamepad1.right_bumper; pa = gamepad1.a; px = gamepad1.x;

            launcher.update();
            telemetry.addData("Power", "%.2f   (d-pad U/D +-0.05, bumpers +-0.01)", power);
            telemetry.addData("Duration", "%.1f s   (d-pad L/R +-0.1)", seconds);
            telemetry.addData("State", launcher.isRunning()
                    ? String.format("%s %.2f, %.1f s left", launcher.getPower() < 0 ? "LAUNCHING" : "LOWERING",
                    launcher.getPower(), launcher.secondsLeft()) : "stopped (floating)");
            telemetry.addLine("A = launch (negative power)   X = lower (positive power)   B = stop");
            telemetry.addLine("launch1 + launch2: mirrored directions, work together");
            telemetry.update();
        }
        launcher.stop();
    }
}
