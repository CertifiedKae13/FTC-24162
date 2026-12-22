package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Blue alliance version of SeventyPointAuto. */
@Autonomous(name = "Seventy Point Blue", group = "Competition")
public class SeventyPointBlueAuto extends SeventyPointAuto {
    @Override
    boolean isBlue() { return true; }
}
