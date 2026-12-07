package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.checkerframework.checker.units.qual.A;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FullFlowerAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeFullAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleLower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleRaise;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeStop;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.AdaptivePurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.IPurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;

/**
 * Alliance auto (a partner also scores on the Hive):
 *   Trip 0: shoot the preload into Cell A, drive to the garden with the intake on, wait for the partner to tip.
 *   Trip 1: shoot the garden balls, drive to flower 2, get balls, drive back and shoot them.
 *   Park at PARK_POSITION. With FORCE_PARK_MS_LEFT left in the match, it drops everything and parks.
 */
@Autonomous
public class ThreeTipAllianceAuto extends KOpMode {
    private static final String TAG = "ThreeTipAllianceAuto";

    KActionSet threeTipAllianceAuto;
    DriveTrain driveTrain;
    Shooter shooter;
    Intake intake;
    Stopper stopper;
    Turret turret;
    FlowerMech flowerMech;
    TurretAutoAlign turretAutoAlign;

    public static final Position ROBOT_START_POS = new Position(768.9, 3251.205, Math.toRadians(0)); // same start as TwoTipSoloAuto; theta is RADIANS
    final Position PARK_POSITION = new Position(300, 1160, Math.toRadians(0)); // same as TwoTipSoloAuto.PARK_POSITION; theta is RADIANS
    static final boolean USE_LIMELIGHT = true; // goal-state tracking only (up Cell / tipping); autos never rezero odometry

    final double AUTO_LENGTH_MS = 30000;
    final double FORCE_PARK_MS_LEFT = 3000;        // TODO-check: enough time to drive to PARK_POSITION from anywhere?
    final double WAIT_FOR_PARTNER_TIP_MS = 5000;   // TODO-measure: how long the partner takes to tip the Hive
    final double FLOWER_INTAKE_MS = 2500;          // TODO-measure: longest the intake runs on a flower trip (it also stops once backed out)

    // Flower 2 and the garden spot are TwoTipSoloAuto's tuned positions, shared so tuning one tunes both.
    static final Position FLOWER_INTAKE_POSITION_2 = TwoTipSoloAuto.FLOWER_INTAKE_POSITION_2;
    static final Position FLOWER_EXIT_POSITION_2 = TwoTipSoloAuto.FLOWER_EXIT_POSITION_2;
    // The robot can't get past y ~3250 here: that is the back wall (it starts against it at ROBOT_START_POS y=3251).
    // TwoTipSoloAuto's garden y (3426) is behind the wall: from the shoot spot the drive strafed into the wall at full
    // power and never moved (2026-12-06 log). Same x, wall y. ALONG_WALL_Y is just off the wall so the move can finish.
    static final double ALONG_WALL_Y = 3230;
    static final Position GARDEN_POS = new Position(TwoTipSoloAuto.GARDEN_POS.getX(), ALONG_WALL_Y, TwoTipSoloAuto.GARDEN_POS.getTheta());

    @Override
    protected void initializeRobotConfig() {
        super.initializeRobotConfig();
        this.allianceColor = AllianceColor.RED;
        SharedData.setAllianceColor(allianceColor);
    }

    @Override
    protected void initializeRobot() {
        super.initializeRobot();
        DriveTrain.setInstanceNull();
        driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        sleep(1000);
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, ROBOT_START_POS);

        threeTipAllianceAuto = new KActionSet();
        threeTipAllianceAuto.setName("ThreeTipAllianceAuto");
        intake = new Intake(opModeUtilities);
        flowerMech = intake.getFlower();
        shooter = new Shooter(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        Turret.setInstanceNull();
        turret = Turret.getInstance(opModeUtilities);
        turretAutoAlign = new TurretAutoAlign(opModeUtilities, turret); // follows SharedData.getTargetPoint() unless a shot picks its own Cell
        if (USE_LIMELIGHT) startAprilTagDetection(turret);

        flowerMech.getServo().setPosition(FlowerMech.UP_POS);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        // ============================ TRIP 0 ============================
        // The delay is picked below, after every path is built, so the paths can plan while the driver picks it.
        WaitAction delayBeforeStart = new WaitAction(0);
        delayBeforeStart.setName("delayBeforeStart");
        threeTipAllianceAuto.addAction(delayBeforeStart);

        // One ShooterRun for the whole auto: it drives the flywheel every loop, each ShootAllAction only switches it on and picks the Cell.
        ShooterRun shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        shooterRun.setName("shooterRun");
        shooterRun.setDependentActions(delayBeforeStart);
        threeTipAllianceAuto.addAction(shooterRun);

        ShootAllAction trip0Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip0Shoot.setName("trip0Shoot");
        trip0Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_1); // Cell A
        trip0Shoot.setShooterReadyTimeoutMs(3500);
        trip0Shoot.setDependentActions(delayBeforeStart);
        threeTipAllianceAuto.addAction(trip0Shoot);



        // Intake starts after the shot (the shot runs the intake itself) and runs until trip0StopIntake.


        // Same as TwoTipSoloAuto: front raised, back lowered; only the back intakes.
        IntakeModuleRaise intakeModuleRaiseFront = new IntakeModuleRaise(intake.getModule(IntakeSide.FRONT));
        intakeModuleRaiseFront.setName("intakeModuleRaiseFront");
        intakeModuleRaiseFront.setDependentActions(delayBeforeStart);
        threeTipAllianceAuto.addAction(intakeModuleRaiseFront);

        IntakeModuleLower intakeModuleLowerBack = new IntakeModuleLower(intake.getModule(IntakeSide.BACK));
        intakeModuleLowerBack.setName("intakeModuleLowerBack");
        intakeModuleLowerBack.setDependentActions(delayBeforeStart);
        threeTipAllianceAuto.addAction(intakeModuleLowerBack);

        // Back side only: a whole-intake IntakeFullAction lowers both sides when it starts, which would undo the front raise.
        IntakeFullAction trip0Intake = new IntakeFullAction(stopper, intake.getModule(IntakeSide.BACK), 1_000_000, IntakeConfig.intakePower);
        trip0Intake.setName("trip0Intake");
        trip0Intake.setDependentActions(trip0Shoot);
        threeTipAllianceAuto.addAction(trip0Intake);

        KServoAutoAction trip1FlowerLower = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        trip1FlowerLower.setName("trip1FlowerLower");
        trip1FlowerLower.setDependentActions(trip0Shoot);
        threeTipAllianceAuto.addAction(trip1FlowerLower);

        FullFlowerAction trip1GoToFlower = new FullFlowerAction(stopper, intake, FLOWER_INTAKE_MS, IntakeConfig.intakePower, flowerMech, driveTrain, FLOWER_INTAKE_POSITION_2, FLOWER_EXIT_POSITION_2);
        trip1GoToFlower.setName("trip1GoToFlower");
        trip1GoToFlower.getGoToFlower().setPlanStartPosition(ROBOT_START_POS); // plan during init, from where trip 0 shoots
        trip1GoToFlower.setDependentActions(trip0Shoot);
        threeTipAllianceAuto.addAction(trip1GoToFlower);

        IPurePursuitAction trip1GoToShoot = new AdaptivePurePursuitAction(driveTrain);
        trip1GoToShoot.setName("trip1GoToShoot");
        trip1GoToShoot.setMaxTimeOutMS(4000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        trip1GoToShoot.addPosition(1037, ALONG_WALL_Y, 0); // was y=3393, behind the wall: stalled at y~3250 until its 4 s timeout
        trip1GoToShoot.setFinalSearchRadiusMM(50);
        trip1GoToShoot.setFinalAngleLockingThresholdDeg(5);
        trip1GoToShoot.setDependentActions(trip1GoToFlower);
        threeTipAllianceAuto.addAction(trip1GoToShoot);

        KServoAutoAction trip1FlowerRaise = new KServoAutoAction(flowerMech.getServo(),FlowerMech.UP_POS);
        trip1FlowerRaise.setName("trip1FlowerRaise");
        trip1FlowerRaise.setDependentActions(trip1GoToFlower);
        threeTipAllianceAuto.addAction(trip1FlowerRaise);

        WaitAction trip0WaitForPartnerTip = new WaitAction(WAIT_FOR_PARTNER_TIP_MS);
        trip0WaitForPartnerTip.setName("trip0WaitForPartnerTip");
        trip0WaitForPartnerTip.setDependentActions(trip1GoToShoot);
        threeTipAllianceAuto.addAction(trip0WaitForPartnerTip);

        ShootAllAction trip1ShootAllAction = new ShootAllAction(turret,stopper,intake,shooter,shooterRun,turretAutoAlign);
        trip1ShootAllAction.setName("trip1ShootAllAction");
        trip1ShootAllAction.setDependentActions(trip0WaitForPartnerTip);
        trip1ShootAllAction.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        threeTipAllianceAuto.addAction(trip1ShootAllAction);
        // Keeps intaking at the garden while the partner tips the Hive.


        // ============================ TRIP 1 ============================



        IPurePursuitAction trip0GoToGarden = new AdaptivePurePursuitAction(driveTrain);
        trip0GoToGarden.setName("trip0GoToGarden");
        trip0GoToGarden.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        trip0GoToGarden.addPosition(GARDEN_POS);
        trip0GoToGarden.setFinalSearchRadiusMM(50);
        trip0GoToGarden.setFinalAngleLockingThresholdDeg(5);
        trip0GoToGarden.setDependentActions(trip1ShootAllAction);
        threeTipAllianceAuto.addAction(trip0GoToGarden);

        ShootAllAction trip1GardenShoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip1GardenShoot.setName("trip1GardenShoot");
        trip1GardenShoot.setTargetPoint(ShooterConfig.TARGET_POINT_1); // Cell A. TODO-check: which Cell is up after the partner tips?
        trip1GardenShoot.setDependentActions(trip0GoToGarden);
        threeTipAllianceAuto.addAction(trip1GardenShoot);















        // ============================ PARK ============================



        IPurePursuitAction park = new AdaptivePurePursuitAction(driveTrain);
        park.setName("park");
        park.addPosition(609.6,2438.4,90);
        park.addPosition(PARK_POSITION);
        park.setDependentActions(trip1GardenShoot);
        threeTipAllianceAuto.addAction(park);

        // Not in the action set: the loop below runs it instead of the auto with FORCE_PARK_MS_LEFT left.
        IPurePursuitAction forcePark = new AdaptivePurePursuitAction(driveTrain);
        forcePark.setName("forcePark");
        forcePark.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        forcePark.addPosition(PARK_POSITION);

        // ============================ INIT: pick the start delay ============================
        // Plan the paths meanwhile: a path left unplanned gets planned during the match, and the robot sits still until it is done.
        SetAutoDelayAction setAutoDelayAction = new SetAutoDelayAction(opModeUtilities, gamepad1);
        setAutoDelayAction.setName("setAutoDelayAction");
        while (!setAutoDelayAction.getIsDone() && opModeInInit()) {
            AdaptivePurePursuitAction.runPrecomputeStepForAll();
            telemetry.addLine(AdaptivePurePursuitAction.precomputeStatus()); // before setAutoDelayAction, which sends the telemetry
            addGoalStateTelemetry();
            addOdometryTelemetry();
            setAutoDelayAction.updateCheckDone();
            initLoop();
        }
        delayBeforeStart.setWaitTimeMS(setAutoDelayAction.getTimeMS());

        // ============================ MATCH ============================
        waitForStartPrecomputingPaths();
        ElapsedTime matchTimer = new ElapsedTime(); // starts when the match starts
        boolean forceParking = false;

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            intake.update();
            turretAutoAlign.updateCheckDone(); // the turret only moves while its action is updated

            if (!forceParking && matchTimer.milliseconds() >= AUTO_LENGTH_MS - FORCE_PARK_MS_LEFT) {
                forceParking = true;
                stopEverythingButDrive(); // the auto actions are not updated any more, so nothing turns them back on
                KLog.d(TAG, "force park at " + matchTimer.milliseconds() + " ms");
            }

            if (forceParking) {
                forcePark.updateCheckDone();
            } else {
                threeTipAllianceAuto.updateCheckDone();
            }
            addGoalStateTelemetry();
            telemetry.update();
        }
        shooter.stop();
        cleanupRobot();
    }

    /** Aim the turret from the start pose during init, so trip 0 shoots without waiting on the turret. */
    @Override
    protected void initLoop() {
        turretAutoAlign.updateCheckDone();
    }

    /** Shooter, intake and turret off: parking only needs the drivetrain. */
    private void stopEverythingButDrive() {
        shooter.stop();
        intake.stop();
        turretAutoAlign.stop();
        KLog.d(TAG, "stopped shooter, intake and turret before parking");
    }
}
