package org.firstinspires.ftc.teamcode.Components;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

abstract class BioBuzzPreloadAutoBase extends LinearOpMode {
    private enum AutoState {
        DRIVE_TO_SHOOT,
        SPINUP,
        FEED,
        RECOVER,
        DRIVE_TO_PARK,
        DONE
    }

    private Follower follower;
    private DriveTrain drive;
    private AutoState state;
    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private int completedFeedCycles;
    private boolean feederRequested;

    protected abstract boolean isRedAlliance();

    @Override
    public final void runOpMode() {
        Pose startPose = startPose();
        Pose shootPose = shootPose();
        Pose parkPose = parkPose();
        validatePoses(startPose, shootPose, parkPose);

        // Do not call DriveTrain.initialize(): Pedro Pathing configures the drive motors.
        drive = new DriveTrain(hardwareMap);
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);

        PathChain startToShoot = linePath(startPose, shootPose);
        PathChain shootToPark = linePath(shootPose, parkPose);

        try {
            telemetry.addLine(isRedAlliance()
                    ? "BIOBUZZ Red: 4 preloads, then Loading Zone park"
                    : "BIOBUZZ Blue: 4 preloads, then Loading Zone park");
            telemetry.addLine("Feeder hardware is a TODO; see setFeederEnabled().");
            telemetry.addData("Start", poseText(startPose));
            telemetry.addData("Shoot", poseText(shootPose));
            telemetry.addData("Park", poseText(parkPose));
            telemetry.update();

            waitForStart();
            if (!opModeIsActive()) {
                return;
            }

            runtime.reset();
            follower.followPath(startToShoot, true);
            setState(AutoState.DRIVE_TO_SHOOT);

            while (opModeIsActive() && state != AutoState.DONE) {
                follower.update();

                if (state != AutoState.DRIVE_TO_PARK
                        && runtime.seconds() >= Constants.BIOBUZZ_AUTO_PARK_START_SECONDS) {
                    beginParking(true, shootToPark, parkPose);
                } else {
                    updateState(shootToPark, parkPose);
                }

                reportStatus(parkPose);
                idle();
            }
        } finally {
            setFeederEnabled(false);
            drive.stop();
            follower.breakFollowing();
        }
    }

    private void updateState(PathChain shootToPark, Pose parkPose) {
        switch (state) {
            case DRIVE_TO_SHOOT:
                if (!follower.isBusy()) {
                    drive.shooter.setPower(Constants.BIOBUZZ_AUTO_SHOOTER_POWER);
                    setState(AutoState.SPINUP);
                } else if (stateTimer.seconds()
                        >= Constants.BIOBUZZ_AUTO_DRIVE_TO_SHOOT_TIMEOUT_SECONDS) {
                    beginParking(true, shootToPark, parkPose);
                }
                break;

            case SPINUP:
                if (shooterInSpeedWindow()) {
                    startFeedCycle();
                } else if (stateTimer.seconds()
                        >= Constants.BIOBUZZ_AUTO_SPINUP_TIMEOUT_SECONDS) {
                    beginParking(false, shootToPark, parkPose);
                }
                break;

            case FEED:
                if (stateTimer.seconds() >= Constants.BIOBUZZ_AUTO_FEED_SECONDS) {
                    setFeederEnabled(false);
                    completedFeedCycles++;
                    if (completedFeedCycles >= Constants.BIOBUZZ_AUTO_PRELOAD_COUNT) {
                        beginParking(false, shootToPark, parkPose);
                    } else {
                        setState(AutoState.RECOVER);
                    }
                }
                break;

            case RECOVER:
                if (shooterInSpeedWindow()
                        || stateTimer.seconds()
                        >= Constants.BIOBUZZ_AUTO_RECOVERY_TIMEOUT_SECONDS) {
                    startFeedCycle();
                }
                break;

            case DRIVE_TO_PARK:
                if (!follower.isBusy()) {
                    setState(AutoState.DONE);
                } else if (stateTimer.seconds()
                        >= Constants.BIOBUZZ_AUTO_PARK_TIMEOUT_SECONDS
                        || runtime.seconds()
                        >= Constants.BIOBUZZ_AUTO_DURATION_SECONDS
                        - Constants.BIOBUZZ_AUTO_STOP_MARGIN_SECONDS) {
                    follower.breakFollowing();
                    setState(AutoState.DONE);
                }
                break;

            case DONE:
                break;

            default:
                throw new IllegalStateException("Unhandled autonomous state: " + state);
        }
    }

    private void startFeedCycle() {
        setFeederEnabled(true);
        setState(AutoState.FEED);
    }

    private void beginParking(boolean routeFromCurrentPose,
                              PathChain shootToPark, Pose parkPose) {
        setFeederEnabled(false);
        drive.shooter.stop();
        follower.breakFollowing();

        PathChain parkPath = routeFromCurrentPose
                ? linePath(follower.getPose(), parkPose)
                : shootToPark;
        follower.followPath(parkPath, true);
        setState(AutoState.DRIVE_TO_PARK);
    }

    private boolean shooterInSpeedWindow() {
        double lower = Constants.BIOBUZZ_AUTO_SHOOTER_TARGET_TPS
                - Constants.BIOBUZZ_AUTO_SHOOTER_TOLERANCE_TPS;
        double upper = Constants.BIOBUZZ_AUTO_SHOOTER_TARGET_TPS
                + Constants.BIOBUZZ_AUTO_SHOOTER_TOLERANCE_TPS;
        double first = Math.abs(drive.shooter.getFirstTicksPerSecond());
        double second = Math.abs(drive.shooter.getSecondTicksPerSecond());
        return first >= lower && first <= upper && second >= lower && second <= upper;
    }

    private void setFeederEnabled(boolean enabled) {
        feederRequested = enabled;
        // TODO: Connect the real feeder/intake motor or servo here once its hardware
        // name, direction, and safe feed behavior are known. No hardware is guessed.
    }

    private void setState(AutoState next) {
        state = next;
        stateTimer.reset();
    }

    private void reportStatus(Pose parkPose) {
        telemetry.addData("State", state);
        telemetry.addData("Auto time", "%.1f / %.1f s",
                runtime.seconds(), Constants.BIOBUZZ_AUTO_DURATION_SECONDS);
        telemetry.addData("Feed cycles (hook TODO)", "%d / %d",
                completedFeedCycles, Constants.BIOBUZZ_AUTO_PRELOAD_COUNT);
        telemetry.addData("Feeder requested", feederRequested);
        telemetry.addData("Feeder", "NOT CONNECTED - implement TODO hook");
        telemetry.addData("Shooter FIRST ticks/s",
                drive.shooter.getFirstTicksPerSecond());
        telemetry.addData("Shooter SECOND ticks/s",
                drive.shooter.getSecondTicksPerSecond());
        telemetry.addData("Pose", poseText(follower.getPose()));
        telemetry.addData("Park target", poseText(parkPose));
        telemetry.update();
    }

    private Pose startPose() {
        if (isRedAlliance()) {
            return new Pose(Constants.BIOBUZZ_AUTO_RED_START_X_IN,
                    Constants.BIOBUZZ_AUTO_RED_START_Y_IN,
                    Constants.BIOBUZZ_AUTO_RED_START_HEADING);
        }
        return new Pose(Constants.BIOBUZZ_AUTO_BLUE_START_X_IN,
                Constants.BIOBUZZ_AUTO_BLUE_START_Y_IN,
                Constants.BIOBUZZ_AUTO_BLUE_START_HEADING);
    }

    private Pose shootPose() {
        if (isRedAlliance()) {
            return new Pose(Constants.BIOBUZZ_AUTO_RED_SHOOT_X_IN,
                    Constants.BIOBUZZ_AUTO_RED_SHOOT_Y_IN,
                    Constants.BIOBUZZ_AUTO_RED_SHOOT_HEADING);
        }
        return new Pose(Constants.BIOBUZZ_AUTO_BLUE_SHOOT_X_IN,
                Constants.BIOBUZZ_AUTO_BLUE_SHOOT_Y_IN,
                Constants.BIOBUZZ_AUTO_BLUE_SHOOT_HEADING);
    }

    private Pose parkPose() {
        if (isRedAlliance()) {
            return new Pose(Constants.BIOBUZZ_AUTO_RED_PARK_X_IN,
                    Constants.BIOBUZZ_AUTO_RED_PARK_Y_IN,
                    Constants.BIOBUZZ_AUTO_RED_PARK_HEADING);
        }
        return new Pose(Constants.BIOBUZZ_AUTO_BLUE_PARK_X_IN,
                Constants.BIOBUZZ_AUTO_BLUE_PARK_Y_IN,
                Constants.BIOBUZZ_AUTO_BLUE_PARK_HEADING);
    }

    private PathChain linePath(Pose start, Pose end) {
        return follower.pathBuilder()
                .addPath(new BezierLine(start, end))
                .setLinearHeadingInterpolation(start.getHeading(), end.getHeading())
                .build();
    }

    private void validatePoses(Pose start, Pose shoot, Pose park) {
        Footprint startFootprint = footprint(start);
        Footprint shootFootprint = footprint(shoot);
        Footprint parkFootprint = footprint(park);

        double middleX = Constants.BIOBUZZ_FIELD_SIZE_IN / 2.0;
        boolean startOnOwnSide = isRedAlliance()
                ? startFootprint.maxX <= middleX
                : startFootprint.minX >= middleX;
        boolean shootOnOwnSide = isRedAlliance()
                ? shootFootprint.maxX <= middleX
                : shootFootprint.minX >= middleX;
        if (!insideField(startFootprint) || !startOnOwnSide
                || !touchesAllianceWall(startFootprint)
                || overlapsAllianceLoadingZone(startFootprint)
                || !insideField(shootFootprint) || !shootOnOwnSide
                || !insideField(parkFootprint)
                || !overlapsAllianceLoadingZone(parkFootprint)) {
            throw new IllegalStateException(
                    "Autonomous pose constants violate the assumed field-zone geometry");
        }
    }

    private boolean touchesAllianceWall(Footprint footprint) {
        return isRedAlliance()
                ? Math.abs(footprint.minX) < 0.01
                : Math.abs(footprint.maxX - Constants.BIOBUZZ_FIELD_SIZE_IN) < 0.01;
    }

    private boolean overlapsAllianceLoadingZone(Footprint footprint) {
        double field = Constants.BIOBUZZ_FIELD_SIZE_IN;
        double depth = Constants.BIOBUZZ_LOADING_ZONE_DEPTH_IN;
        double width = Constants.BIOBUZZ_LOADING_ZONE_WIDTH_IN;
        // The manual's PARK criterion is partial presence; the assumed 18-inch robot
        // cannot fit fully within the zone's approximately 11-inch depth.
        return isRedAlliance()
                ? overlaps(footprint, 0, depth, field - width, field)
                : overlaps(footprint, field - depth, field, 0, width);
    }

    private Footprint footprint(Pose pose) {
        double cos = Math.abs(Math.cos(pose.getHeading()));
        double sin = Math.abs(Math.sin(pose.getHeading()));
        double halfX = (cos * Constants.BIOBUZZ_ROBOT_LENGTH_IN
                + sin * Constants.BIOBUZZ_ROBOT_WIDTH_IN) / 2.0;
        double halfY = (sin * Constants.BIOBUZZ_ROBOT_LENGTH_IN
                + cos * Constants.BIOBUZZ_ROBOT_WIDTH_IN) / 2.0;
        return new Footprint(pose.getX() - halfX, pose.getX() + halfX,
                pose.getY() - halfY, pose.getY() + halfY);
    }

    private boolean insideField(Footprint footprint) {
        double field = Constants.BIOBUZZ_FIELD_SIZE_IN;
        return footprint.minX >= 0 && footprint.maxX <= field
                && footprint.minY >= 0 && footprint.maxY <= field;
    }

    private boolean overlaps(Footprint footprint, double minX, double maxX,
                             double minY, double maxY) {
        return footprint.maxX > minX && footprint.minX < maxX
                && footprint.maxY > minY && footprint.minY < maxY;
    }

    private String poseText(Pose pose) {
        return String.format("(%.1f, %.1f, %.3f)", pose.getX(), pose.getY(),
                pose.getHeading());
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

@Autonomous(name = "BIOBUZZ Red - 4 Preloads + Park", group = "Autonomous")
public final class RedBioBuzzPreloadAuto extends BioBuzzPreloadAutoBase {
    @Override
    protected boolean isRedAlliance() {
        return true;
    }
}
