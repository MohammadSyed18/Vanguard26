package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BIOBUZZ Blue Park", group = "Autonomous")
public final class BlueBioBuzzParkAuto extends BioBuzzParkAutoBase {
    @Override
    protected boolean isRedAlliance() {
        return false;
    }
}
