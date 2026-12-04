package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE alliance: shoot, intake, shoot, then the timed strafe the opposite way (-STRAFE_POWER). Blue start side is fixed. */
@Autonomous(name = "Shoot Intake Shoot BLUE", group = "Competition")
public class ShootIntakeShootBlueAuto extends ShootThenForwardAuto {
    @Override
    int lockAlliance() { return -1; }
}
