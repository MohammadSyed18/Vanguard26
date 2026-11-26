package org.firstinspires.ftc.teamcode.Components;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

abstract class BioBuzzParkAutoBase extends LinearOpMode {
    private static final double FIELD_SIZE_IN = 144.0;
    private static final double ROBOT_LENGTH_IN = 18.0;
    private static final double ROBOT_WIDTH_IN = 18.0;
    private static final double START_TAPE_GAP_IN = 1.5;
    private static final double PARK_WALL_GAP_IN = 3.0;
    private static final double PARK_CENTER_Y_IN = 108.0;
    private static final double MIN_PARK_TAPE_MARGIN_IN = 1.5;

    private static final Zone RED_ZONE = new Zone(0.0, 11.0, 96.5, 119.5);
    private static final Zone BLUE_ZONE = new Zone(133.0, 144.0, 24.5, 47.5);

    // Robot center is one half-length from the red wall; its footprint clears the zone tape.
    private static final Pose START_RED = new Pose(
            ROBOT_LENGTH_IN / 2.0,
            120.0 + START_TAPE_GAP_IN + ROBOT_WIDTH_IN / 2.0,
            0.0);
    // Park inside the zone, 3 in. off the wall and centered along the zone's y-axis.
    private static final Pose PARK_RED = new Pose(
            PARK_WALL_GAP_IN + ROBOT_LENGTH_IN / 2.0,
            PARK_CENTER_Y_IN,
            0.0);
    // Blue poses are a 180-degree rotation of the red poses about field center.
    private static final Pose START_BLUE = rotateAcrossField(START_RED);
    private static final Pose PARK_BLUE = rotateAcrossField(PARK_RED);

    protected abstract boolean isRedAlliance();

    @Override
    public final void runOpMode() {
        validateGeometry();
        Follower follower = Constants.createFollower(hardwareMap);
        Pose startPose = isRedAlliance() ? START_RED : START_BLUE;
        Pose parkPose = isRedAlliance() ? PARK_RED : PARK_BLUE;
        PathChain parkPath = follower.pathBuilder()
                .addPath(new BezierLine(startPose, parkPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), parkPose.getHeading())
                .build();

        try {
            follower.setStartingPose(startPose);
            telemetry.addLine(isRedAlliance() ? "BIOBUZZ Red Park" : "BIOBUZZ Blue Park");
            telemetry.addLine("Ready. Press START to drive directly to the loading zone.");
            telemetry.addData("Park pose", "(%.1f, %.1f, %.3f)",
                    parkPose.getX(), parkPose.getY(), parkPose.getHeading());
            telemetry.update();

            waitForStart();
            if (isStopRequested()) {
                return;
            }

            follower.followPath(parkPath, true);
            while (opModeIsActive() && follower.isBusy()) {
                follower.update();
                telemetry.addData("X", follower.getPose().getX());
                telemetry.addData("Y", follower.getPose().getY());
                telemetry.addData("Heading", follower.getPose().getHeading());
                telemetry.update();
                idle();
            }
        } finally {
            follower.breakFollowing();
        }
    }

    private static Pose rotateAcrossField(Pose pose) {
        return new Pose(
                FIELD_SIZE_IN - pose.getX(),
                FIELD_SIZE_IN - pose.getY(),
                pose.getHeading() + Math.PI);
    }

    private static void validateGeometry() {
        validateAllianceGeometry(START_RED, PARK_RED, RED_ZONE, true);
        validateAllianceGeometry(START_BLUE, PARK_BLUE, BLUE_ZONE, false);
    }

    private static void validateAllianceGeometry(Pose start, Pose park, Zone zone, boolean red) {
        Footprint startFootprint = footprint(start);
        Footprint parkFootprint = footprint(park);
        if (!insideField(startFootprint) || !insideField(parkFootprint)) {
            throw new IllegalStateException("Autonomous footprint extends outside the field");
        }

        double startWallGap = red ? startFootprint.minX : FIELD_SIZE_IN - startFootprint.maxX;
        if (Math.abs(startWallGap) > 1e-6 || overlaps(startFootprint, zone)) {
            throw new IllegalStateException("Start pose must touch its wall and clear the loading zone");
        }

        double parkWallGap = red
                ? parkFootprint.minX
                : FIELD_SIZE_IN - parkFootprint.maxX;
        double parkTapeMargin = Math.min(
                parkFootprint.minY - zone.minY,
                zone.maxY - parkFootprint.maxY);
        if (parkWallGap < 2.0 || !overlaps(parkFootprint, zone)
                || parkTapeMargin < MIN_PARK_TAPE_MARGIN_IN) {
            throw new IllegalStateException("Park pose must clear the wall and safely overlap its zone");
        }
    }

    private static Footprint footprint(Pose pose) {
        double heading = pose.getHeading();
        double halfX = (Math.abs(Math.cos(heading)) * ROBOT_LENGTH_IN
                + Math.abs(Math.sin(heading)) * ROBOT_WIDTH_IN) / 2.0;
        double halfY = (Math.abs(Math.sin(heading)) * ROBOT_LENGTH_IN
                + Math.abs(Math.cos(heading)) * ROBOT_WIDTH_IN) / 2.0;
        return new Footprint(
                pose.getX() - halfX, pose.getX() + halfX,
                pose.getY() - halfY, pose.getY() + halfY);
    }

    private static boolean insideField(Footprint footprint) {
        return footprint.minX >= 0.0 && footprint.minY >= 0.0
                && footprint.maxX <= FIELD_SIZE_IN && footprint.maxY <= FIELD_SIZE_IN;
    }

    private static boolean overlaps(Footprint footprint, Zone zone) {
        return footprint.maxX > zone.minX && footprint.minX < zone.maxX
                && footprint.maxY > zone.minY && footprint.minY < zone.maxY;
    }

    private static final class Zone {
        final double minX;
        final double maxX;
        final double minY;
        final double maxY;

        Zone(double minX, double maxX, double minY, double maxY) {
            this.minX = minX;
            this.maxX = maxX;
            this.minY = minY;
            this.maxY = maxY;
        }
    }

    private static final class Footprint {
        final double minX;
        final double maxX;
        final double minY;
        final double maxY;

        Footprint(double minX, double maxX, double minY, double maxY) {
            this.minX = minX;
            this.maxX = maxX;
            this.minY = minY;
            this.maxY = maxY;
        }
    }
}
