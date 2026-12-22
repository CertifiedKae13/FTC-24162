package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Red alliance version of SeventyPointAuto. */
@Autonomous(name = "Seventy Point Red", group = "Competition")
public class SeventyPointRedAuto extends SeventyPointAuto {
    @Override
    boolean isBlue() { return false; }
}
