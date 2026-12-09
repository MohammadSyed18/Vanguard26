package org.firstinspires.ftc.teamcode.Components;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BIOBUZZ Blue - 4 Preloads + Park", group = "Autonomous")
public final class BlueBioBuzzPreloadAuto extends BioBuzzPreloadAutoBase {
    @Override
    protected boolean isRedAlliance() {
        return false;
    }
}
