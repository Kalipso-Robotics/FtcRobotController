package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import android.graphics.Bitmap;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.DecideBranchAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagCalibrationAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction.Cell;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.WaitForHiveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FullFlowerAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeFullAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeStop;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightAprilTagCamera;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightStreamSource;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagObservation;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.AdaptivePurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.IPurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;

import java.io.File;
import java.util.Locale;

/**
 * Adaptive Hive solo auto (Red). Only the setup so far, copied from TwoTipSoloAuto:
 *   - init: odometry, every module, turret aim, Limelight Hive tracking, start delay, path planning
 *   - match loop: runs the trips, and force parks with FORCE_PARK_MS_LEFT left
 * The trips themselves are not written yet (see "TRIPS GO HERE" in runOpMode).
 */
@Autonomous(name = "AdaptiveHiveSoloAuto", group = "Auto")
public class AdaptiveHiveSoloAuto extends KOpMode {

    // ===================== FIELD SPOTS =====================
    // Same start and park as TwoTipSoloAuto. theta is RADIANS.
    public static final Position ROBOT_START_POS = new Position(787, 3417.5, Math.toRadians(0));
    final static Position PARK_POSITION = new Position(309.12, 1271.89, Math.toRadians(180));

    final static Position FLOWER_INTAKE_POSITION_2 = new Position(482,2392,Math.toRadians(0));

    final static boolean FLOWER_SIDE_ONLY = true;

    // ===================== TIMING =====================
    final double AUTO_LENGTH_MS = 30000;      // a match auto is 30 seconds
    final double FORCE_PARK_MS_LEFT = 2700;   // with this much time left, drop everything and park (TODO-check: enough from anywhere?)
    static final boolean USE_LIMELIGHT = true; // true = track which Hive Cell is up / tipping with the Limelight

    // ===================== ROBOT PARTS =====================
    KActionSet adaptiveAuto;              // every action of the auto goes in here
    public DriveTrain driveTrain;


    AprilTagDetectionAction detection;
    Shooter shooter = null;
    Intake intake = null;
    Stopper stopper = null;
    Turret turret = null;
    FlowerMech flowerMech = null;
    TurretAutoAlign turretAutoAlign = null; // keeps the turret pointed at the target Cell
    ShooterRun shooterRun = null;           // keeps the shooter spinning; shared by every shot
    AprilTagCalibrationAction exposureCalibration = null; // tunes the Limelight exposure during init (null = no Limelight)

    // Kept only for the telemetry screens (addInitScreen / addMatchScreen)
    WaitForHiveAction lookAfterPreload = null;
    DecideBranchAction afterPreload = null;
    ElapsedTime hiveTestTimer = new ElapsedTime(); // match time, for the "decided at" line
    double decidedAtMs = -1;
    LimelightStreamSource limelightVideo = null; // camera stream during the auto (null = no Limelight)

    @Override
    protected void initializeRobotConfig() {
        super.initializeRobotConfig();
        this.allianceColor = AllianceColor.RED;
        SharedData.setAllianceColor(allianceColor);
    }

    @Override
    protected void initializeRobot() {
        super.initializeRobot();

        // Drive + odometry: start counting position from ROBOT_START_POS.
        DriveTrain.setInstanceNull(); // never reuse last OpMode's drivetrain
        driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        sleep(1000); // let the IMU settle before odometry starts
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, ROBOT_START_POS);

        adaptiveAuto = new KActionSet();
        adaptiveAuto.setName("adaptiveAuto");

        detection = new AprilTagDetectionAction(opModeUtilities,allianceColor);

        // Modules
        intake = new Intake(opModeUtilities);
        flowerMech = intake.getFlower();
        shooter = new Shooter(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        Turret.setInstanceNull();
        turret = Turret.getInstance(opModeUtilities);
        turretAutoAlign = new TurretAutoAlign(opModeUtilities, turret);

        // Statics outlive an OpMode: never start with last match's Hive. Nothing shot yet, so Cell A is up.
        SharedData.resetHiveState(Cell.A);
        if (USE_LIMELIGHT) {
            startAprilTagDetection(turret);
            // Tunes the Limelight exposure during init. The turret already points the camera at Cell A (initLoop).
            // It needs 4 of our tags in view; if it does not finish before START, stopCalibrationIfUnfinished
            // puts the saved exposure back.
            // All 8 of our tags count: a good frame is ANY 3 of them, so the other Cell's flickering tags can only help
            // (they no longer reset the count), and it works from any spot, whichever Cell the camera faces.
            // Calibrate on the outermost tag of the Cell on the robot's half (high-y half = Cell A: red 34 / blue 42,
            // low-y half = Cell B: red 33 / blue 41), the same tag the Hive up check uses.
            HiveStateDetectionAction.Cell calibrationCell = HiveStateDetectionAction.Cell.B;
            if (ROBOT_START_POS.getY() >= FieldConfig.FIELD_MM / 2) calibrationCell = HiveStateDetectionAction.Cell.A;
            exposureCalibration = new AprilTagCalibrationAction(hardwareMap.get(Limelight3A.class, "limelight"), allianceColor, calibrationCell);

            // Limelight video (its own tag boxes drawn on) to the Driver Station "Camera Stream" and the Dashboard Camera card.
            limelightVideo = new LimelightStreamSource();
            CameraStreamSource stream = continuation -> {
                Bitmap frame = limelightVideo.getLatestFrame();
                // Never hand out null: FTC Dashboard's stream thread crashes on a null frame and never restarts.
                Bitmap safe = frame != null ? frame : Bitmap.createBitmap(320, 240, Bitmap.Config.ARGB_8888);
                continuation.dispatch(consumer -> consumer.accept(safe));
            };
            CameraStreamServer.getInstance().setSource(stream);
            FtcDashboard.getInstance().startCameraStream(stream, 20); // 20 fps cap: 0 = no cap spins a core
        }

        // Flower arm up so it fits in the starting box.
        flowerMech.getServo().setPosition(FlowerMech.UP_POS);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        HiveStateDetectionAction hiveStateDetectionAction = new HiveStateDetectionAction(detection,turret,allianceColor);
        hiveStateDetectionAction.setName("hiveStateDetectionAction");
        adaptiveAuto.addAction(hiveStateDetectionAction);
        // Start delay: the real time is picked by the driver below, after the paths are built.
        WaitAction delayBeforeStart = new WaitAction(0);
        delayBeforeStart.setName("delayBeforeStart");
        adaptiveAuto.addAction(delayBeforeStart);

        // Shooter spins up after the delay. Starts aimed at Cell A (TARGET_POINT_1).
        shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        shooterRun.setName("shooterRun");
        shooterRun.setDependentActions(delayBeforeStart);
        adaptiveAuto.addAction(shooterRun);


        // ===================== TRIPS GO HERE =====================
        // Each trip waits on delayBeforeStart (or the trip before it) with setDependentActions.
        ShootAllAction preloadShoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        preloadShoot.setName("preloadShoot");
        preloadShoot.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        preloadShoot.setDependentActions(delayBeforeStart);
        //adaptiveAuto.addAction(preloadShoot);

        IntakeFullAction intakeFullAction = new IntakeFullAction(stopper, intake, 1_000_000, IntakeConfig.intakePower);
        intakeFullAction.setName("intakeFullAction");
        intakeFullAction.setDependentActions(preloadShoot);
        adaptiveAuto.addAction(intakeFullAction);

        IPurePursuitAction goToGarden = new AdaptivePurePursuitAction(driveTrain);
        goToGarden.setName("goToGarden");
        goToGarden.addPosition(329,3378,0);
        goToGarden.setMaxTimeOutMS(1500);
        goToGarden.setDependentActions(preloadShoot);
        adaptiveAuto.addAction(goToGarden);

        IntakeStop intakeStop = new IntakeStop(intakeFullAction);
        intakeStop.setName("intakeStop");
        intakeStop.setDependentActions(goToGarden);
        adaptiveAuto.addAction(intakeStop);

        lookAfterPreload = WaitForHiveAction.untilKnown(Cell.A,2000);
        lookAfterPreload.setName("lookAfterPreload");
        lookAfterPreload.setDependentActions(preloadShoot);
        adaptiveAuto.addAction(lookAfterPreload);

        AdaptivePurePursuitAction goToShootAfterMakesPreload = new AdaptivePurePursuitAction(driveTrain);
        goToShootAfterMakesPreload.setName("goToShootAfterMakesPreload");
        goToShootAfterMakesPreload.addPosition(573, 2983, 90);
        goToShootAfterMakesPreload.addPosition(720, 1177, 90);
        goToShootAfterMakesPreload.addPosition(1190, 403, 90);

        ShootAllAction gardenShootAllActionAfterMiss = new ShootAllAction(turret,stopper,intake,shooter,shooterRun,turretAutoAlign);
        gardenShootAllActionAfterMiss.setName("gardenShootAllActionAfterMiss");
        gardenShootAllActionAfterMiss.setTargetPoint(ShooterConfig.TARGET_POINT_1);

        afterPreload = new DecideBranchAction(
                () -> lookAfterPreload.getActionResult() != null && lookAfterPreload.getActionResult().get() == Cell.B,
                goToShootAfterMakesPreload, gardenShootAllActionAfterMiss);
        afterPreload.setName("afterPreload");
        afterPreload.setDependentActions(lookAfterPreload,goToGarden);
        adaptiveAuto.addAction(afterPreload);

        gardenShootAllActionAfterMiss.setDependentActions(afterPreload);
        adaptiveAuto.addAction(gardenShootAllActionAfterMiss);
        goToShootAfterMakesPreload.setDependentActions(afterPreload);
        adaptiveAuto.addAction(goToShootAfterMakesPreload);

        //Decision 2 Miss Branch
        /*
        FullFlowerAction goToFlowerAfterShootGarden = new FullFlowerAction(stopper, intake, 2000, IntakeConfig.intakePower, flowerMech,
                driveTrain, FLOWER_INTAKE_POSITION_2 , FLOWER_SIDE_ONLY);
        goToFlowerAfterShootGarden.setName("goToFlowerAfterShootGarden");
        goToFlowerAfterShootGarden.setDependentActions(gardenShootAllActionAfterMiss);
        adaptiveAuto.addAction(goToFlowerAfterShootGarden);

        AdaptivePurePursuitAction goToShootAfterFlower = new AdaptivePurePursuitAction(driveTrain);
        goToShootAfterFlower.setName("goToShootAfterFlower");
        goToShootAfterFlower.addPosition(720, 1177, 90);
        goToShootAfterFlower.addPosition(1190, 403, 90);
        goToShootAfterFlower.setDependentActions(goToFlowerAfterShootGarden);
        adaptiveAuto.addAction(goToShootAfterFlower);

        ShootAllAction shootAtFlower1 = new ShootAllAction(turret,stopper,intake,shooter,shooterRun,turretAutoAlign);
        shootAtFlower1.setName("shootAtFlower1");
        shootAtFlower1.setDependentActions(goToShootAfterFlower);
        adaptiveAuto.addAction(shootAtFlower1);

         */
        //Makes It branch

        ShootAllAction ShootAtFlower1MakesPreload = new ShootAllAction(turret,stopper,intake,shooter,shooterRun,turretAutoAlign);
        ShootAtFlower1MakesPreload.setName("ShootAtFlower1MakesPreload");
        ShootAtFlower1MakesPreload.setDependentActions(goToShootAfterMakesPreload);
        adaptiveAuto.addAction(ShootAtFlower1MakesPreload);


        //Decisions

        // PARKING COMMENTED OUT (testing the Hive decision). Force park path: used only when time runs out.
//        IPurePursuitAction forcePark = new AdaptivePurePursuitAction(driveTrain);
//        forcePark.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing
//        forcePark.setName("forcePark");
//        forcePark.addPosition(PARK_POSITION);

        // Driver picks the start delay with gamepad1. Paths plan meanwhile, so they are ready at START.
        SetAutoDelayAction setAutoDelayAction = new SetAutoDelayAction(opModeUtilities, gamepad1);
        setAutoDelayAction.setName("setAutoDelayAction");
        setAutoDelayAction.setShowTelemetry(false); // the init screen below shows the delay
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE); // columns line up
        // One loop until START: plan paths, pick the delay, calibrate, and show it all on one screen.
        while (opModeInInit()) {
            AdaptivePurePursuitAction.runPrecomputeStepForAll();
            if (!setAutoDelayAction.getIsDone()) setAutoDelayAction.updateCheckDone();
            initLoop();
            addInitScreen(setAutoDelayAction);
            telemetry.update();
            idle();
        }
        delayBeforeStart.setWaitTimeMS(setAutoDelayAction.getTimeMS());

        stopCalibrationIfUnfinished();
        ElapsedTime matchTimer = new ElapsedTime(); // starts when the match starts
        hiveTestTimer.reset();
        boolean forceParking = false;
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            KLog.d("Loop_Speed", () -> (int) loopMs + "ms odoBad=" + SharedData.getUnhealthyCounter());
            intake.update();
            turretAutoAlign.updateCheckDone(); // the turret only moves while this is updated

            // PARKING COMMENTED OUT (testing the Hive decision): the auto runs the whole time, no force park.
//            boolean timeToPark = matchTimer.milliseconds() >= AUTO_LENGTH_MS - FORCE_PARK_MS_LEFT;
//            if (timeToPark && !forceParking) {
//                forceParking = true;
//                stopEverythingButDrive();
//                KLog.d("AdaptiveHiveSoloAuto", "force park at " + matchTimer.milliseconds() + " ms");
//            }
//
//            if (forceParking) {
//                forcePark.updateCheckDone();   // the auto's actions are not updated any more
//            } else {
                adaptiveAuto.updateCheckDone();
//            }
            KLog.d("Odometry", () -> "Position: " + SharedData.getOdometryWheelIMUPosition());
            addMatchScreen(forceParking);
            telemetry.update();
        }
        shooter.stop();
        if (limelightVideo != null) {
            CameraStreamServer.getInstance().setSource(null);
            FtcDashboard.getInstance().stopCameraStream();
            limelightVideo.close();
        }
        cleanupRobot();
    }

    /**
     * Runs over and over during init:
     *   - aims the turret from the start pose, so the first shot does not wait on the turret
     *   - runs the Limelight exposure calibration until it is done
     */
    @Override
    protected void initLoop() {
        turretAutoAlign.updateCheckDone();

        boolean calibrationRunning = exposureCalibration != null && !exposureCalibration.getIsDone();
        if (calibrationRunning) {
            exposureCalibration.updateCheckDone();
        }
    }

    /**
     * START was pressed. If the calibration is still searching, the Limelight may be sitting on flickering test
     * settings: stop the search and put the last saved settings back, so the auto sees the tags.
     */
    private void stopCalibrationIfUnfinished() {
        boolean calibrationUnfinished = exposureCalibration != null && !exposureCalibration.getIsDone();
        if (!calibrationUnfinished) return;

        exposureCalibration.cancel();
        File savedFile = LimelightAprilTagCamera.latestExposureFile();
        if (savedFile == null) {
            KLog.d("AdaptiveHiveSoloAuto", "calibration unfinished at START, no saved settings to go back to");
            return;
        }
        // An HTTP call to the Limelight: on its own thread, so the match start never waits on it.
        new Thread(() -> {
            try {
                LimelightAprilTagCamera.applyCameraFile(savedFile); // exposure, gain and black level
                KLog.d("AdaptiveHiveSoloAuto", "calibration unfinished at START, camera back to " + savedFile.getName());
            } catch (Exception e) {
                KLog.d("AdaptiveHiveSoloAuto", "calibration unfinished at START, could not set the camera back: " + e);
            }
        }).start();
    }

    // ===================== TELEMETRY =====================
    // Monospace, every line kept under ~32 characters so it fits the Driver Station screen on one line.

    private static final String LINE = "================================";

    private void section(String title) {
        telemetry.addLine(("== " + title + " " + LINE).substring(0, LINE.length()));
    }

    /** Init screen: 1 Limelight calibration, 2 odometry, 3 paths + delay, then whether everything is done. */
    private void addInitScreen(SetAutoDelayAction delay) {
        boolean pathsDone = AdaptivePurePursuitAction.allPrecomputeDone();
        boolean calibDone = exposureCalibration == null || exposureCalibration.getIsDone();
        boolean delayDone = delay.getIsDone();

        section("1 LIMELIGHT");
        if (exposureCalibration == null) {
            telemetry.addLine("Calib  off");
        } else {
            // e.g. "up 1190.0: 2/2 tags, steady 0/50" -> "up 1190.0: 2/2 tags 0/50"
            telemetry.addLine("Calib  " + exposureCalibration.getStatus().replace(", steady", ""));
        }
        addVisionLines();

        section("2 ODOMETRY");
        addOdometryLine();

        section("3 PATHS + DELAY");
        telemetry.addLine("Paths  " + (pathsDone ? "READY" : "planning... WAIT"));
        telemetry.addLine(String.format(Locale.US, "Delay  %.1f s  %s", delay.getTimeMS() / 1000.0,
                delayDone ? "CONFIRMED" : "not confirmed"));
        if (!delayDone) telemetry.addLine("       DPAD L/R change, LB+RB ok");

        section("STATUS");
        if (pathsDone && calibDone && delayDone) {
            telemetry.addLine("ALL DONE - PRESS START");
        } else {
            StringBuilder notDone = new StringBuilder("NOT DONE:");
            if (!calibDone) notDone.append(" calib");
            if (!pathsDone) notDone.append(" paths");
            if (!delayDone) notDone.append(" delay");
            telemetry.addLine(notDone.toString());
            if (!pathsDone) telemetry.addLine("DO NOT PRESS START (paths)");
        }
    }

    /** Match screen: 1 Limelight (what it sees), 2 odometry, 3 the auto (time, Hive look, decision). */
    private void addMatchScreen(boolean forceParking) {
        section("1 LIMELIGHT");
        addVisionLines();

        section("2 ODOMETRY");
        addOdometryLine();

        section("3 AUTO");
        telemetry.addLine(String.format(Locale.US, "Time   %.1f s%s", hiveTestTimer.seconds(), forceParking ? "  PARKING" : ""));
        if (lookAfterPreload == null) return;
        String lookStatus;
        if (!lookAfterPreload.getHasStarted()) lookStatus = "not started";
        else if (!lookAfterPreload.getIsDone()) lookStatus = "waiting...";
        else lookStatus = lookAfterPreload.timedOut() ? "TIMED OUT" : "got answer";
        telemetry.addLine("Look   " + lookStatus);

        if (afterPreload.getChosen() == null) {
            telemetry.addLine("Pick   not yet");
            return;
        }
        if (decidedAtMs < 0) decidedAtMs = hiveTestTimer.milliseconds();
        boolean madeIt = afterPreload.getChosen().getName().equals("goToShootAfterMakesPreload");
        telemetry.addLine(String.format(Locale.US, "Pick   %s @%.1fs", madeIt ? "B up: drive+shoot" : "miss: garden", decidedAtMs / 1000));
    }

    /** Tags in view, the up Cell, and the Cell being checked. */
    private void addVisionLines() {
        if (aprilTagDetectionAction == null) {
            telemetry.addLine("Vision off");
            return;
        }
        // Every tag in the newest frame, marked with its Cell (A / B), or "-" if it is not one of ours.
        StringBuilder ids = new StringBuilder();
        int seenA = 0, seenB = 0;
        for (TagObservation tag : aprilTagDetectionAction.getLatestTags()) {
            char cell = AprilTagConfig.ownCellOf(tag.getTagId(), allianceColor);
            if (cell == 'A') seenA++;
            if (cell == 'B') seenB++;
            ids.append(' ').append(tag.getTagId()).append(cell == 0 ? "-" : String.valueOf(cell));
        }
        telemetry.addLine("Tags   A=" + seenA + " B=" + seenB + (ids.length() == 0 ? " none" : ids.toString()));

        // Hive status for the half the robot is on: odometry is in our alliance's own frame, so high-y half = Cell A,
        // low-y half = Cell B for both alliances. That half's Cell up = Hive UP, the other Cell up = Hive DOWN.
        Cell halfCell = Cell.B;
        if (SharedData.getOdometryWheelIMUPosition().getY() >= FieldConfig.FIELD_MM / 2) halfCell = Cell.A;
        Cell upCell = SharedData.getHiveUpCell();
        String hive;
        if (SharedData.isHiveTipping()) hive = "TIPPING";
        else if (upCell == null) hive = "unknown";
        else hive = upCell == halfCell ? "UP" : "DOWN";
        telemetry.addLine("Hive   " + hive + "  (" + halfCell + " half)");

        if (hiveStateDetectionAction != null) {
            String from = hiveStateDetectionAction.isLookCellFromAuto() ? "auto" : "robot half";
            telemetry.addLine("Check  " + hiveStateDetectionAction.getLookCell() + " (" + from + ")");
        }
    }

    private void addOdometryLine() {
        Position p = SharedData.getOdometryWheelIMUPosition();
        telemetry.addLine(String.format(Locale.US, "x %.0f  y %.0f  h %.1f deg", p.getX(), p.getY(), Math.toDegrees(p.getTheta())));
    }

    /** Shooter, intake and turret off: parking only needs the drivetrain. */
    private void stopEverythingButDrive() {
        shooter.stop();
        intake.stop();
        turretAutoAlign.stop();
        SharedData.stopHiveLook(); // a Hive wait cut off by the park must not leave vision reading "no tags" as "down"
        KLog.d("AdaptiveHiveSoloAuto", "stopped shooter, intake and turret before parking");
    }
}
