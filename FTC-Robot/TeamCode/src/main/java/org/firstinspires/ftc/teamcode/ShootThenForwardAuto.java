package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * Shoot, run the intake for 1 second, shoot again, then strafe sideways for 1 second. The drivetrain stays stopped
 * until the strafe at the end. Same robot setup, start-pose selector, odometry and safety stops as MainAuto2 (it only replaces the
 * routine). Reuses the Launcher shooter and the "intake" motor exactly as the teleop uses it.
 *
 * 1. SHOOT: the Launcher fires once (both launch motors, launch direction) at SHOT_POWER for SHOT_SECONDS, then the
 *    arm goes back DOWN (the Launcher's lower, positive power) for LOWER_SECONDS, then stops. Every shoot step does this.
 * 2. INTAKE: the intake runs at INTAKE_POWER for INTAKE_SECONDS (a timed run, no sensor), then stops.
 * 3. SHOOT again, the same as step 1.
 * 4. STRAFE: after the last shot the robot strafes sideways for STRAFE_SECONDS, then stops. RED uses STRAFE_POWER as it is,
 *    BLUE uses the opposite sign. Nothing else drives.
 * This is the shared routine. The two autos you select are ShootIntakeShootRedAuto and ShootIntakeShootBlueAuto; they
 * only fix the alliance (start side and strafe direction) through lockAlliance().
 * Each step starts only after the one before it has finished.
 */
public abstract class ShootThenForwardAuto extends MainAuto2 {
    // ===== TUNABLE =====
    static final double SHOT_POWER = 1.0;                         // launch power, 0..1
    static final double SHOT_SECONDS = Launcher.LAUNCH_SECONDS;   // how long the launch motors run (0.5 s)
    static final double LOWER_POWER = 1.0;                        // power for taking the arm back down after a shot, 0..1
    static final double LOWER_SECONDS = 1.5;                      // how long it lowers: set so the arm just reaches the bottom
    static final double INTAKE_POWER = 1.0;                       // same as MainTeleOP2's intake-in power
    static final double INTAKE_SECONDS = 1.5;                     // timed intake run
    static final double STRAFE_POWER = -1.0;                       // strafe speed, 0..1
    static final double STRAFE_SECONDS = 0.5;                     // how long it strafes, then it stops

    @Override
    void runSequence() {
        Launcher launcher = new Launcher(hardwareMap);
        DcMotor intake = hardwareMap.tryGet(DcMotor.class, "intake");   // skipped if it is not in the configuration
        if (intake != null) intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);   // as in the teleop
        DcMotor extra = hardwareMap.tryGet(DcMotor.class, "extension");   // the extra intake: always does what the intake does
        if (extra != null) {
            extra.setDirection(DcMotor.Direction.REVERSE);                // mounted the opposite way, as in the teleop
            extra.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        shoot(launcher);                                    // 1. shoot
        if (!opModeIsActive() || isAborted()) return;

        if (extra != null) extra.setPower(INTAKE_POWER);
        if (intake != null) intake.setPower(INTAKE_POWER);  // 2. intake for INTAKE_SECONDS, then stop
        pauseUpdating(INTAKE_SECONDS);                      //    (waits with the odometry kept fresh and the drivetrain stopped)
        if (intake != null) intake.setPower(0.0);
        if (extra != null) extra.setPower(0.0);
        if (!opModeIsActive() || isAborted()) return;

        shoot(launcher);                                    // 3. shoot again
        if (!opModeIsActive() || isAborted()) return;
        drive(1, 20);
        strafeFor(lockAlliance() > 0 ? STRAFE_POWER : -STRAFE_POWER, STRAFE_SECONDS);   // 4. red = strafe right, blue = strafe left
    }

    /** One shot: fire the Launcher, wait until it has stopped, then lower the arm and wait until that has stopped too. */
    private void shoot(Launcher launcher) {
        launcher.fire(SHOT_POWER, SHOT_SECONDS);
        waitFor(launcher);
        if (!opModeIsActive() || isAborted()) return;
        launcher.lower(LOWER_POWER, LOWER_SECONDS);
        waitFor(launcher);
    }

    /** Wait here until the Launcher's current move is over (odometry kept fresh, drivetrain stopped). */
    private void waitFor(Launcher launcher) {
        while (opModeIsActive() && launcher.isRunning()) {
            launcher.update();
            pauseUpdating(0.02);
        }
        launcher.stop();
    }
}
