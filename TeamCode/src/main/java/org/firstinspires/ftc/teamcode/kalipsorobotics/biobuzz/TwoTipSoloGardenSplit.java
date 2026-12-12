package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action; import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.MoveStraightPIDAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FullFlowerAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeFullAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleLower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleRaise;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeStop;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point; import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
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
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallVision;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.HiveTagLocalizer.Cell;

/**
 * Copy of TwoTipSoloAuto without the Hive check. Route (design: specs/002-two-tip-garden-split/data-model.md):
 *   0. Preload -> Cell A.
 *   1. Garden: intake, shoot only 2 of 4 at Cell A (PARTIAL_SHOOT_MS feed window).
 *   2. Cross to FLOWER_1_FRONT (arm UP), shoot the other 2 at Cell B.
 *   3. Flower 1: straight away, arm DOWN, straight in (intake on), shoot Cell B in place, straight out, arm UP.
 *   4. Flower 2: drive there turning (arm UP), arm DOWN, straight in (intake on), straight out, arm LIFT.
 *   5. U back: straight across at y 2300 turning to -90, then down x ~750..900, out of the parking zone, to CORNER_PARK_POS, shoot Cell B,
 *      arm DOWN over the parking zone (x 0..300, y 600..1200).
 * Arm rule: it moves only while the robot is still, and is UP on every path except the U back (LIFT).
 * The arm is driven on its raw servo, which skips FlowerMech's interlock: the back intake is lowered in trip 0 and
 * nothing here raises it.
 *
 * Dashboard (Config tab, "TwoTipSoloGardenSplit"): PARTIAL_SHOOT_MS, F1_BACKOFF_MM, F1_EXIT_MM, F2_EXIT_MM, FORCE_PARK_MS_LEFT.
 * Read when the actions are built, so change them before INIT. Logs: Auto_GardenSplit, Shooting_ShootAction, servo_action.
 */
@Config
@Autonomous
public class TwoTipSoloGardenSplit extends KOpMode {
    private static final String TAG = "Auto_GardenSplit";

    // ===================== Dashboard-tunable =====================
    /** Garden shot feed window: long enough for 2 balls, ends before ball 3. 450 let all 4 out (12-11 log: 480 ms open). TODO-measure */
    public static double PARTIAL_SHOOT_MS = 200;
    /** Flower 1: straight drive away from the flower before the arm drops. Must exceed the arm's swing reach. TODO-measure */
    public static double F1_BACKOFF_MM = 150;
    /** Flower 1: straight drive out of the flower (arm at LIFT) before stowing it UP. TODO-measure */
    public static double F1_EXIT_MM = 150;
    /** Flower 2: straight drive out of the flower (arm at LIFT) before the U turns, so the arm never swings through it. TODO-measure */
    public static double F2_EXIT_MM = 150;
    /** Force park this long before the end: stow + drive up to ~2.4 m + arm down. TODO-measure */
    public static double FORCE_PARK_MS_LEFT = 4000;

    // ===================== Positions (theta RADIANS) =====================
    static final Position ROBOT_START_POS = TwoTipSoloAuto.ROBOT_START_POS;
    static final Position GARDEN_POS = TwoTipSoloAuto.GARDEN_POS;
    /** In front of flower 1, arm side (back) toward it: the garden-ball shot and flower 1 shot spot. */
    static final Position FLOWER_1_FRONT = TwoTipSoloAuto.FLOWER_INTAKE_POSITION_1;
    static final Position FLOWER_2_SETUP = TwoTipSoloAuto.FLOWER_INTAKE_POSITION_2;
    /** Where flower 2's straight push-in ends (PUSH_IN_MM behind FLOWER_2_SETUP). */
    static final Position FLOWER_2_END = TwoTipSoloAuto.FLOWER_2_END;
    // Body reach measured at CORNER_ZERO_POSITION: 278 mm back, 188 mm side, ~336 mm to a corner.
    /** U back: straight across at flower 2's y; the turn to -90 ends here (own path, angle lock). Turning corner reach 336 -> x <= 1086, leg at 1165. */
    static final Position U_HIGH_POINT = new Position(750, 2300, Math.toRadians(-90));
    /** U back: down at x 750..900 facing -y (side reach 188 -> x <= 1058 beside the Hive, leg at 1165), far from the zone. */
    static final Position U_MID_POINT = new Position(900, 900, Math.toRadians(-90));
    /** Corner park: front to the low-y wall, back + arm toward the parking zone (+y). TODO-measure x (arm x must be < 300). */
    static final Position CORNER_PARK_POS = new Position(300, 300, Math.toRadians(-90));

    final double flower1IntakeMS = 800; // TODO-measure
    final double flower2IntakeMS = 800; // TODO-measure
    final double AUTO_LENGTH_MS = 30000;
    static final boolean USE_LIMELIGHT = true; // goal-state tracking only; autos never rezero odometry
    final BallVision.Detector ballDetector = BallVision.Detector.TFLITE;

    KActionSet auto;
    public DriveTrain driveTrain;
    Shooter shooter = null;
    Intake intake = null;
    Stopper stopper = null;
    Turret turret = null;
    FlowerMech flowerMech = null;
    TurretAutoAlign turretAutoAlign = null;
    BallVision ballVision = null;
    ShooterRun shooterRun = null;
    KServoAutoAction parkArmDown = null; // force park only fires before this starts, so a finished park is never undone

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
        auto = new KActionSet();
        auto.setName("gardenSplitAuto");
        intake = new Intake(opModeUtilities);
        flowerMech = intake.getFlower();
        shooter = new Shooter(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        Turret.setInstanceNull();
        turret = Turret.getInstance(opModeUtilities);
        turretAutoAlign = new TurretAutoAlign(opModeUtilities, turret);
        SharedData.resetHiveState(Cell.A); // statics outlive an OpMode: nothing shot yet, so A is up
        if (USE_LIMELIGHT) startAprilTagDetection(turret);
        flowerMech.getServo().setPosition(FlowerMech.UP_POS);
        SharedData.resetBallInformation();
        ballVision = BallVision.start(hardwareMap, ballDetector, false);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        //============================ TRIP 0: preload -> Cell A ============================
        WaitAction delayBeforeStart = new WaitAction(0); // picked below, after the paths are built
        delayBeforeStart.setName("delayBeforeStart");
        auto.addAction(delayBeforeStart);

        shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        shooterRun.setName("shooterRun");
        shooterRun.setDependentActions(delayBeforeStart);
        auto.addAction(shooterRun);

        ShootAllAction trip0Shoot = shoot("trip0Shoot", ShooterConfig.TARGET_POINT_1, delayBeforeStart);
        trip0Shoot.setShooterReadyTimeoutMs(3500);

        IntakeModuleRaise intakeModuleRaiseFront = new IntakeModuleRaise(intake.getModule(IntakeSide.FRONT));
        intakeModuleRaiseFront.setName("intakeModuleRaiseFront");
        intakeModuleRaiseFront.setDependentActions(delayBeforeStart);
        auto.addAction(intakeModuleRaiseFront);

        // Back (flower) intake down for the whole auto: the arm may only be down while it is.
        IntakeModuleLower intakeModuleLowerBack = new IntakeModuleLower(intake.getModule(IntakeSide.BACK));
        intakeModuleLowerBack.setName("intakeModuleLowerBack");
        intakeModuleLowerBack.setDependentActions(delayBeforeStart);
        auto.addAction(intakeModuleLowerBack);

        //============================ TRIP 1: garden, 2 of 4 -> Cell A ============================
        IPurePursuitAction trip1GoToGarden = new AdaptivePurePursuitAction(driveTrain);
        trip1GoToGarden.setMaxTimeOutMS(1500); // give up if blocked (TODO-measure)
        trip1GoToGarden.setName("trip1GoToGarden");
        trip1GoToGarden.addPosition(GARDEN_POS);
        trip1GoToGarden.setFinalSearchRadiusMM(50);
        trip1GoToGarden.setFinalAngleLockingThresholdDeg(5);
        trip1GoToGarden.setDependentActions(trip0Shoot);
        auto.addAction(trip1GoToGarden);

        IntakeFullAction trip1IntakeFullAction = new IntakeFullAction(stopper, intake.getModule(IntakeSide.BACK), 1_000_000, IntakeConfig.intakePower);
        trip1IntakeFullAction.setName("trip1IntakeFullAction");
        trip1IntakeFullAction.setDependentActions(trip0Shoot);
        auto.addAction(trip1IntakeFullAction);

        IntakeStop trip1StopIntake = new IntakeStop(trip1IntakeFullAction);
        trip1StopIntake.setName("trip1StopIntake");
        trip1StopIntake.setDependentActions(trip1GoToGarden);
        auto.addAction(trip1StopIntake);

        ShootAllAction gardenShootA = shoot("gardenShootA", ShooterConfig.TARGET_POINT_1, trip1GoToGarden);
        gardenShootA.setShootTimeMs(PARTIAL_SHOOT_MS); // 2 go, 2 stay behind the stopper

        //============================ TRIP 2: cross, other 2 -> Cell B (arm UP) ============================
        IPurePursuitAction crossToFlower1 = new AdaptivePurePursuitAction(driveTrain);
        crossToFlower1.setName("crossToFlower1");
        crossToFlower1.setMaxTimeOutMS(4000); // TODO-measure
        crossToFlower1.setPlanStartPosition(GARDEN_POS);
        // Same waypoints as TwoTipSoloAuto.nt2GoToShoot (shifted for the corrected start pose; the old 550,1600 / 800,425 were not).
        crossToFlower1.addPosition(559.12, 1771.89, 105);
        crossToFlower1.addPosition(809.12, 596.89, 105);
        crossToFlower1.addPosition(FLOWER_1_FRONT);
        crossToFlower1.setFinalSearchRadiusMM(50);
        crossToFlower1.setFinalAngleLockingThresholdDeg(5);
        crossToFlower1.setDependentActions(gardenShootA);
        auto.addAction(crossToFlower1);

        ShootAllAction f1FrontShootB = shoot("f1FrontShootB", ShooterConfig.TARGET_POINT_2, crossToFlower1);

        //============================ TRIP 3: flower 1 -> Cell B in place ============================
        // At 90 deg the flower (y 30) is behind the robot: + drives away from it, - drives into it.
        MoveStraightPIDAction f1Away = straight("f1Away", F1_BACKOFF_MM, f1FrontShootB); // arm UP
        KActionSet f1Intake = buildFlowerIntake("f1", F1_BACKOFF_MM + FullFlowerAction.PUSH_IN_MM, flower1IntakeMS);
        f1Intake.setDependentActions(f1Away);
        auto.addAction(f1Intake);

        ShootAllAction f1ShootB = shoot("f1ShootB", ShooterConfig.TARGET_POINT_2, f1Intake); // arm DOWN, robot still
        MoveStraightPIDAction f1Out = straight("f1Out", F1_EXIT_MM, f1ShootB); // arm DOWN: straight out, then pivot up (as TwoTipSoloAuto's flower back-up)
        KServoAutoAction f1Stow = arm("f1Stow", FlowerMech.UP_POS, f1Out);

        //============================ TRIP 4: flower 2 ============================
        IPurePursuitAction toFlower2 = new AdaptivePurePursuitAction(driveTrain); // arm UP, turns along the way
        toFlower2.setName("toFlower2");
        toFlower2.setMaxTimeOutMS(5000); // TODO-measure
        toFlower2.setPlanStartPosition(new Position(FLOWER_1_FRONT.getX(),
                FLOWER_1_FRONT.getY() - FullFlowerAction.PUSH_IN_MM + F1_EXIT_MM, FLOWER_1_FRONT.getTheta()));
        toFlower2.addPosition(700, 900, 0); // x 700: a turning corner (303 mm) stays out of the parking zone (x < 300)
        toFlower2.addPosition(FLOWER_2_SETUP);
        toFlower2.setFinalSearchRadiusMM(50);
        toFlower2.setFinalAngleLockingThresholdDeg(5);
        toFlower2.setDependentActions(f1Stow);
        auto.addAction(toFlower2);

        // At 0 deg flower 2 (x 63) is behind the robot: - drives into it.
        KActionSet f2Intake = buildFlowerIntake("f2", FullFlowerAction.PUSH_IN_MM, flower2IntakeMS);
        f2Intake.setDependentActions(toFlower2);
        auto.addAction(f2Intake);

        //============================ TRIP 5: U back, Cell B, park ============================
        // At 0 deg + drives away from the wall (+x): straight out of the flower (arm DOWN), then lift, before any turn.
        MoveStraightPIDAction f2Out = straight("f2Out", F2_EXIT_MM, f2Intake);
        KServoAutoAction f2Lift = arm("f2Lift", FlowerMech.LIFT_POS, f2Out);

        // Two paths: only a path's last point is angle-locked, so the turn gets its own path and is done above the Hive.
        IPurePursuitAction uTurn = new AdaptivePurePursuitAction(driveTrain); // arm LIFT (Darren's call)
        uTurn.setName("uTurn");
        uTurn.setMaxTimeOutMS(3000); // TODO-measure
        uTurn.setPlanStartPosition(new Position(FLOWER_2_END.getX() + F2_EXIT_MM, FLOWER_2_END.getY(), FLOWER_2_END.getTheta()));
        uTurn.addPosition(U_HIGH_POINT);
        uTurn.setFinalSearchRadiusMM(50);
        uTurn.setFinalAngleLockingThresholdDeg(5);
        uTurn.setDependentActions(f2Lift);
        auto.addAction(uTurn);

        IPurePursuitAction uDescend = new AdaptivePurePursuitAction(driveTrain); // arm LIFT, already facing -y
        uDescend.setName("uDescend");
        uDescend.setMaxTimeOutMS(4000); // TODO-measure
        uDescend.setPlanStartPosition(U_HIGH_POINT);
        uDescend.addPosition(U_MID_POINT);
        uDescend.addPosition(CORNER_PARK_POS);
        uDescend.setFinalSearchRadiusMM(50);
        uDescend.setFinalAngleLockingThresholdDeg(5);
        uDescend.setDependentActions(uTurn);
        auto.addAction(uDescend);

        ShootAllAction cornerShootB = shoot("cornerShootB", ShooterConfig.TARGET_POINT_2, uDescend);
        parkArmDown = arm("parkArmDown", FlowerMech.DOWN_POS, cornerShootB);

        //============================ FORCE PARK ============================
        // Arm UP before driving, the same safe tail as the U, then the arm over the zone. Precomputed from the
        // last path's end; if the robot is > 300 mm from that when it starts, AdaptivePurePursuitAction replans from the
        // robot (it sits still while it does).
        KActionSet forcePark = new KActionSet();
        forcePark.setName("forcePark");
        KServoAutoAction fpStow = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        fpStow.setName("fpStow");
        forcePark.addAction(fpStow);
        IPurePursuitAction fpDrive = new AdaptivePurePursuitAction(driveTrain);
        fpDrive.setName("fpDrive");
        fpDrive.setMaxTimeOutMS(3000); // TODO-measure
        fpDrive.addPosition(U_MID_POINT);
        fpDrive.addPosition(CORNER_PARK_POS);
        fpDrive.setDependentActions(fpStow);
        forcePark.addAction(fpDrive);
        KServoAutoAction fpArmDown = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        fpArmDown.setName("fpArmDown");
        fpArmDown.setDependentActions(fpDrive);
        forcePark.addAction(fpArmDown);

        // Pick the start delay while the paths plan (an unplanned path plans during the match, robot sitting still).
        SetAutoDelayAction setAutoDelayAction = new SetAutoDelayAction(opModeUtilities, gamepad1);
        setAutoDelayAction.setName("setAutoDelayAction");
        while (!setAutoDelayAction.getIsDone() && opModeInInit()) {
            AdaptivePurePursuitAction.runPrecomputeStepForAll();
            telemetry.addLine(AdaptivePurePursuitAction.precomputeStatus());
            addGoalStateTelemetry();
            addOdometryTelemetry();
            setAutoDelayAction.updateCheckDone();
            initLoop();
        }
        delayBeforeStart.setWaitTimeMS(setAutoDelayAction.getTimeMS());

        waitForStartPrecomputingPaths();
        ElapsedTime matchTimer = new ElapsedTime();
        boolean forceParking = false;
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            KLog.d("Loop_Speed", () -> (int) loopMs + "ms odoBad=" + SharedData.getUnhealthyCounter());
            intake.update();
            turretAutoAlign.updateCheckDone();

            boolean timeToPark = matchTimer.milliseconds() >= AUTO_LENGTH_MS - FORCE_PARK_MS_LEFT;
            if (timeToPark && !forceParking && !parkArmDown.getHasStarted()) {
                forceParking = true;
                stopEverythingButDrive();
                driveTrain.setPower(0); // auto actions stop updating; the arm stows before the park drive takes over
                KLog.d(TAG, "event=forcePark t=" + matchTimer.milliseconds());
            }

            if (forceParking) {
                forcePark.updateCheckDone();
            } else {
                auto.updateCheckDone();
            }
            KLog.d("Odometry", () -> "Position: " + SharedData.getOdometryWheelIMUPosition());
            addGoalStateTelemetry();
            telemetry.update();
        }
        shooter.stop();
        ballVision.close();
        cleanupRobot();
    }

    // ===================== builders (each adds its action to the auto) =====================

    private ShootAllAction shoot(String name, Point cell, Action after) {
        ShootAllAction s = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        s.setName(name);
        s.setTargetPoint(cell);
        s.setDependentActions(after);
        auto.addAction(s);
        return s;
    }

    private KServoAutoAction arm(String name, double pos, Action after) {
        KServoAutoAction a = new KServoAutoAction(flowerMech.getServo(), pos);
        a.setName(name);
        a.setDependentActions(after);
        auto.addAction(a);
        return a;
    }

    private MoveStraightPIDAction straight(String name, double mm, Action after) {
        MoveStraightPIDAction m = new MoveStraightPIDAction(driveTrain, mm);
        m.setTimeoutMS(1000); // TODO-measure
        m.setName(name);
        m.setDependentActions(after);
        auto.addAction(m);
        return m;
    }

    /**
     * One flower, robot still at its setup spot: arm DOWN -> straight in pushMM backward (intake on) -> wait -> intake
     * off. The drive only starts once the arm is down. Same moves as FullFlowerAction, which lowers the arm while its
     * push-in already drives. The caller sets the set's dependencies and adds it to the auto.
     */
    private KActionSet buildFlowerIntake(String name, double pushMM, double intakeMS) {
        KActionSet set = new KActionSet();
        set.setName(name + "Intake");

        KServoAutoAction armDown = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        armDown.setName(name + "ArmDown");
        set.addAction(armDown);

        IntakeFullAction intakeOn = new IntakeFullAction(stopper, intake.getModule(ModuleConfig.FLOWER_SIDE), 1_000_000, IntakeConfig.intakePower);
        intakeOn.setName(name + "IntakeOn");
        set.addAction(intakeOn);

        MoveStraightPIDAction driveIn = new MoveStraightPIDAction(driveTrain, -pushMM); // negative = backward, arm first
        driveIn.setTimeoutMS(1000);
        driveIn.setFinishOnPass(true); // overshooting into the flower is fine
        driveIn.setName(name + "DriveIn");
        driveIn.setDependentActions(armDown);
        set.addAction(driveIn);

        WaitAction wait = new WaitAction(intakeMS);
        wait.setName(name + "Wait");
        wait.setDependentActions(driveIn);
        set.addAction(wait);

        IntakeStop intakeOff = new IntakeStop(intakeOn);
        intakeOff.setName(name + "IntakeOff");
        intakeOff.setDependentActions(wait);
        set.addAction(intakeOff);
        return set;
    }

    /** Aim the turret at the target from the start pose during init, so trip 0 shoots without waiting on it. */
    @Override
    protected void initLoop() {
        turretAutoAlign.updateCheckDone();
    }

    /** Shooter, intake and turret off: parking only needs the drivetrain and the arm. */
    private void stopEverythingButDrive() {
        shooter.stop();
        intake.stop();
        turretAutoAlign.stop();
        SharedData.stopHiveLook();
        KLog.d(TAG, "event=stopForPark");
    }
}
