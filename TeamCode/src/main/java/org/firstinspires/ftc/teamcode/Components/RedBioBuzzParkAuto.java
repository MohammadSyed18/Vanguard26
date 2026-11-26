package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BIOBUZZ Red Park", group = "Autonomous")
public final class RedBioBuzzParkAuto extends BioBuzzParkAutoBase {
    @Override
    protected boolean isRedAlliance() {
        return true;
    }
}
