package org.firstinspires.ftc.teamcode.kalipsorobotics.test.cameraVision;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath.VisionPickupAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleLower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.archive.AdaptivePurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.IPurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallVision;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;

/**
 * Test auto for VisionPickupAction: shoot the preload, drive to LOOK_POSITION, then run VisionPickupAction again and
 * again (a new one each time the last one ends) until the auto is over. No shooting after the preload, no park.
 */
@Disabled
@Autonomous
public class VisionPickupActionTest extends KOpMode {
    KActionSet visionPickupActionTest;
    public DriveTrain driveTrain;
    Shooter shooter = null;
    Intake intake = null;
    Stopper stopper = null;
    Turret turret = null;
    FlowerMech flowerMech = null;
    TurretAutoAlign turretAutoAlign = null;
    BallVision ballVision = null;
    VisionPickupAction visionPickup = null; // the pickup running now (see runVisionPickupForever)
    int pickupCount = 0;

    final BallVision.Detector ballDetector = BallVision.Detector.TFLITE; // or COLOR_BLOB (tune its HSV first)
    final Position ROBOT_START_POS = new Position(784, 3426, Math.toRadians(0)); // same start as ThreeTipSoloAuto; theta is RADIANS
    final Position LOOK_POSITION = new Position(384, 2163, Math.toRadians(54.2)); // where the camera looks for balls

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
        visionPickupActionTest = new KActionSet();
        visionPickupActionTest.setName("visionPickupActionTest");
        intake = new Intake(opModeUtilities);
        flowerMech = intake.getFlower();
        shooter = new Shooter(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        Turret.setInstanceNull();
        turret = Turret.getInstance(opModeUtilities);
        turretAutoAlign = new TurretAutoAlign(opModeUtilities, turret);

        flowerMech.getServo().setPosition(FlowerMech.UP_POS);
        // Every ball the camera sees goes into SharedData.getBallInformation() (field mm), which VisionPickupAction reads.
        SharedData.resetBallInformation();
        ballVision = BallVision.start(hardwareMap, ballDetector, false);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        //============================TRIP 0==========================
        // Preload into Cell A, like ThreeTipSoloAuto.
        ShooterRun shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        shooterRun.setName("shooterRun");
        visionPickupActionTest.addAction(shooterRun);

        ShootAllAction trip0Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip0Shoot.setName("trip0Shoot");
        trip0Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_1); // Cell A
        trip0Shoot.setShooterReadyTimeoutMs(3500);
        visionPickupActionTest.addAction(trip0Shoot);

        IntakeModuleLower intakeModuleLowerFront = new IntakeModuleLower(intake.getModule(IntakeSide.FRONT));
        intakeModuleLowerFront.setName("intakeModuleLowerFront");
        visionPickupActionTest.addAction(intakeModuleLowerFront);

        IntakeModuleLower intakeModuleLowerBack = new IntakeModuleLower(intake.getModule(IntakeSide.BACK));
        intakeModuleLowerBack.setName("intakeModuleLowerBack");
        visionPickupActionTest.addAction(intakeModuleLowerBack);
        //END OF TRIP 0

        //============================TRIP 1==========================
        IPurePursuitAction trip1GoToLook = new AdaptivePurePursuitAction(driveTrain);
        trip1GoToLook.setMaxTimeOutMS(4000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        trip1GoToLook.setName("trip1GoToLook");
        trip1GoToLook.addPosition(LOOK_POSITION);
        trip1GoToLook.setDependentActions(trip0Shoot);
        visionPickupActionTest.addAction(trip1GoToLook);
        //END OF TRIP 1

        waitForStartPrecomputingPaths();

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            intake.update();
            turretAutoAlign.updateCheckDone(); // the turret only moves while its action is updated

            visionPickupActionTest.updateCheckDone();
            if (trip1GoToLook.getIsDone()) {
                runVisionPickupForever();
            }

            telemetry.addData("pickups", pickupCount);
            telemetry.addData("last end reason", visionPickup == null ? "-" : visionPickup.getEndReason());
            KLog.d("Odometry", () -> "Position: " + SharedData.getOdometryWheelIMUPosition());
            telemetry.update();
        }
        shooter.stop();
        ballVision.close();
        cleanupRobot();
    }

    /**
     * Keeps a VisionPickupAction running: when one ends, start a new one.
     * (An action only runs once, so each pickup needs a new VisionPickupAction.)
     */
    private void runVisionPickupForever() {
        if (visionPickup == null || visionPickup.getIsDone()) {
            pickupCount++;
            visionPickup = new VisionPickupAction(driveTrain, stopper, intake, allianceColor);
            visionPickup.setName("visionPickup" + pickupCount);
        }
        visionPickup.updateCheckDone();
    }

    /** Aim the turret at the target from the start pose during init, so trip 0 shoots without waiting on the turret. */
    @Override
    protected void initLoop() {
        turretAutoAlign.updateCheckDone();
    }
}
