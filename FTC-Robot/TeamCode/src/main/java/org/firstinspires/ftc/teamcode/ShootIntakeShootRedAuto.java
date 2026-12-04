package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED alliance: shoot, intake, shoot, then the timed strafe (STRAFE_POWER). Red start side is fixed (no alliance choice at INIT). */
@Autonomous(name = "Shoot Intake Shoot RED", group = "Competition")
public class ShootIntakeShootRedAuto extends ShootThenForwardAuto {
    @Override
    int lockAlliance() { return 1; }
}
