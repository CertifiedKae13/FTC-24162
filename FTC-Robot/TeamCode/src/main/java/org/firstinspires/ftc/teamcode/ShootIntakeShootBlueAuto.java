package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE alliance: forward 5 in, stop 0.5 s, shoot once. Blue start side is fixed. */
@Autonomous(name = "Shoot Intake Shoot BLUE", group = "Competition")
public class ShootIntakeShootBlueAuto extends ShootThenForwardAuto {
    @Override
    int lockAlliance() { return -1; }
}
