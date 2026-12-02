package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FullFlowerAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeFullAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleLower;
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
 *   Trip 1: shoot the garden balls, get balls from flower 2, drive back and shoot them.
 *   Park at PARK_POINT. With FORCE_PARK_MS_LEFT left in the match, it drops everything and parks.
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

    public static final Position ROBOT_START_POS = new Position(803.28, 3416, Math.toRadians(0)); // same start as TwoTipSoloAuto; theta is RADIANS
    final Point PARK_POINT = new Point(348, 1260);
    static final boolean USE_LIMELIGHT = true; // goal-state tracking only (up Cell / tipping); autos never rezero odometry

    final double AUTO_LENGTH_MS = 30000;
    final double FORCE_PARK_MS_LEFT = 3000;        // TODO-check: enough time to drive to PARK_POINT from anywhere?
    final double WAIT_FOR_PARTNER_TIP_MS = 5000;   // TODO-measure: how long the partner takes to tip the Hive
    final double FLOWER_INTAKE_MS = 2500;          // TODO-measure: longest the intake runs on a flower trip (it also stops once backed out)

    // Flowers sit 63.5 mm off the wall, so the robot stops on the field side (+), not past the wall (-).
    private static final double FLOWER_INTAKE_OFFSET_MM = 280 + 250;
    private static final double FLOWER_EXIT_OFFSET_MM = 400;
    static final Position FLOWER_INTAKE_POSITION_2 = new Position(FieldConfig.FLOWER_2_POINT.getX() + FLOWER_INTAKE_OFFSET_MM, FieldConfig.FLOWER_2_POINT.getY(), Math.toRadians(0));
    static final Position FLOWER_EXIT_POSITION_2 = new Position(FieldConfig.FLOWER_2_POINT.getX() + FLOWER_EXIT_OFFSET_MM, FieldConfig.FLOWER_2_POINT.getY(), Math.toRadians(0));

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


        IntakeModuleLower intakeModuleLowerFront = new IntakeModuleLower(intake.getModule(IntakeSide.FRONT));
        intakeModuleLowerFront.setName("intakeModuleLowerFront");
        intakeModuleLowerFront.setDependentActions(delayBeforeStart);
        threeTipAllianceAuto.addAction(intakeModuleLowerFront);

        IntakeModuleLower intakeModuleLowerBack = new IntakeModuleLower(intake.getModule(IntakeSide.BACK));
        intakeModuleLowerBack.setName("intakeModuleLowerBack");
        intakeModuleLowerBack.setDependentActions(delayBeforeStart);
        threeTipAllianceAuto.addAction(intakeModuleLowerBack);

        IntakeFullAction trip0Intake = new IntakeFullAction(stopper, intake, 1_000_000, IntakeConfig.intakePower);
        trip0Intake.setName("trip0Intake");
        trip0Intake.setDependentActions(trip0Shoot, intakeModuleLowerFront);
        threeTipAllianceAuto.addAction(trip0Intake);

        IPurePursuitAction trip0GoToGarden = new AdaptivePurePursuitAction(driveTrain);
        trip0GoToGarden.setName("trip0GoToGarden");
        trip0GoToGarden.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        trip0GoToGarden.addPosition(333, 3393, 0);
        trip0GoToGarden.setDependentActions(trip0Shoot);
        threeTipAllianceAuto.addAction(trip0GoToGarden);


        KServoAutoAction trip1FlowerLower = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        trip1FlowerLower.setName("trip1FlowerLower");
        trip1FlowerLower.setDependentActions(trip0Shoot);
        threeTipAllianceAuto.addAction(trip1FlowerLower);

        FullFlowerAction trip1GoToFlower = new FullFlowerAction(stopper, intake, FLOWER_INTAKE_MS, IntakeConfig.intakePower, flowerMech, driveTrain, FLOWER_INTAKE_POSITION_2, FLOWER_EXIT_POSITION_2);
        trip1GoToFlower.setName("trip1GoToFlower");
        trip1GoToFlower.setDependentActions(trip0Shoot, trip1FlowerLower);
        threeTipAllianceAuto.addAction(trip1GoToFlower);

        // Keeps intaking at the garden while the partner tips the Hive.
        WaitAction trip0WaitForPartnerTip = new WaitAction(WAIT_FOR_PARTNER_TIP_MS);
        trip0WaitForPartnerTip.setName("trip0WaitForPartnerTip");
        trip0WaitForPartnerTip.setDependentActions(trip1GoToFlower);
        threeTipAllianceAuto.addAction(trip0WaitForPartnerTip);

        IntakeStop trip0StopIntake = new IntakeStop(trip0Intake);
        trip0StopIntake.setName("trip0StopIntake");
        trip0StopIntake.setDependentActions(trip0WaitForPartnerTip);
        threeTipAllianceAuto.addAction(trip0StopIntake);

        // ============================ TRIP 1 ============================
        ShootAllAction trip1GardenShoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip1GardenShoot.setName("trip1GardenShoot");
        trip1GardenShoot.setTargetPoint(ShooterConfig.TARGET_POINT_1); // Cell A. TODO-check: which Cell is up after the partner tips?
        trip1GardenShoot.setDependentActions(trip0StopIntake);
        threeTipAllianceAuto.addAction(trip1GardenShoot);



        KServoAutoAction trip1FlowerRaise = new KServoAutoAction(flowerMech.getServo(),FlowerMech.UP_POS);
        trip1FlowerRaise.setName("trip1FlowerRaise");
        trip1FlowerRaise.setDependentActions(trip1GoToFlower);
        threeTipAllianceAuto.addAction(trip1FlowerRaise);

        IPurePursuitAction trip1GoToShoot = new AdaptivePurePursuitAction(driveTrain);
        trip1GoToShoot.setName("trip1GoToShoot");
        trip1GoToShoot.setMaxTimeOutMS(4000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        trip1GoToShoot.addPosition(1037, 3393, 0);
        trip1GoToShoot.setDependentActions(trip1GoToFlower, trip1FlowerRaise);
        threeTipAllianceAuto.addAction(trip1GoToShoot);

        ShootAllAction trip1FlowerShoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip1FlowerShoot.setName("trip1FlowerShoot");
        trip1FlowerShoot.setTargetPoint(ShooterConfig.TARGET_POINT_1); // Cell A. TODO-check: which Cell is up now?
        trip1FlowerShoot.setDependentActions(trip1GoToShoot);
        threeTipAllianceAuto.addAction(trip1FlowerShoot);

        // ============================ PARK ============================
        IPurePursuitAction park = new AdaptivePurePursuitAction(driveTrain);
        park.setName("park");
        park.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        park.addPosition(PARK_POINT.getX(), PARK_POINT.getY(), 180); // TODO-check: park heading
        park.setDependentActions(trip1FlowerShoot);
        threeTipAllianceAuto.addAction(park);

        // Not in the action set: the loop below runs it instead of the auto with FORCE_PARK_MS_LEFT left.
        IPurePursuitAction forcePark = new AdaptivePurePursuitAction(driveTrain);
        forcePark.setName("forcePark");
        forcePark.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        forcePark.addPosition(PARK_POINT.getX(), PARK_POINT.getY(), 180); // TODO-check: park heading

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
