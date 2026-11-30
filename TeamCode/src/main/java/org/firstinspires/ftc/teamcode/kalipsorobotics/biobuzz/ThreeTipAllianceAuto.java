package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeFullAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleLower;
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
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.AdaptivePurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.IPurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallVision;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;

public class ThreeTipAllianceAuto extends KOpMode {
    KActionSet threeTipAllianceAuto;
    public DriveTrain driveTrain;
    Shooter shooter = null;
    Intake intake = null;
    Stopper stopper = null;
    Turret turret = null;
    FlowerMech flowerMech = null;
    TurretAutoAlign turretAutoAlign = null;
    BallVision ballVision = null;

    final double waitForShooterRunMS = 0.0;
    final double flowerIntakeMS = 2500;            // TODO-measure: longest the intake runs on a flower trip (it also stops once backed out)
    final double visionPickupTimeoutMS = 6000;     // TODO-measure: trip 4 gives up picking up after this, to leave time to shoot and park
    final BallVision.Detector ballDetector = BallVision.Detector.TFLITE; // or COLOR_BLOB (tune its HSV first)
    public static final Position ROBOT_START_POS = new Position(803.28, 3416, Math.toRadians(0)); // faces -y (into the field); theta is RADIANS. -90 confirmed from 2026-11-26 TeleOp drive log
    final Point PARK_POINT = new Point(370, 1260);
    final double AUTO_LENGTH_MS = 30000;
    static final boolean USE_LIMELIGHT = true; // goal-state tracking only (up Cell / tipping); autos never rezero odometry
    final double FORCE_PARK_MS_LEFT = 3000;// TODO-check: enough time to drive to PARK_POINT from anywhere?



    // Flowers sit 63.5 mm off the wall, so the robot stops on the field side (+), not past the wall (-).
    static final private double FLOWER_INTAKE_OFFSET_MM = 280 + 250;
    static final private double FLOWER_EXIT_OFFSET_MM = 400;
    static public final Position FLOWER_INTAKE_POSITION_1 = new Position(FieldConfig.FLOWER_1_POINT.getX(), FieldConfig.FLOWER_1_POINT.getY() + FLOWER_INTAKE_OFFSET_MM, Math.toRadians(90));
    final static public Position FLOWER_EXIT_POSITION_1 = new Position(FieldConfig.FLOWER_1_POINT.getX(), FieldConfig.FLOWER_1_POINT.getY() + FLOWER_EXIT_OFFSET_MM, Math.toRadians(90));
    static public final Position FLOWER_INTAKE_POSITION_2 = new Position(FieldConfig.FLOWER_2_POINT.getX() + FLOWER_INTAKE_OFFSET_MM, FieldConfig.FLOWER_2_POINT.getY(), Math.toRadians(0));
    public final static Position FLOWER_EXIT_POSITION_2 = new Position(FieldConfig.FLOWER_2_POINT.getX() + FLOWER_EXIT_OFFSET_MM, FieldConfig.FLOWER_2_POINT.getY(), Math.toRadians(0));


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
        turretAutoAlign = new TurretAutoAlign(opModeUtilities, turret); // follows SharedData.getTargetPoint() (Cell on the robot's end); each ShooterRun names its own Cell
        if (USE_LIMELIGHT) startAprilTagDetection(turret);
        // No BeamBreakCountAction: the beam breaks are not on the robot yet (V2), and building it needs their sensors in the
        // hardware map. Trip 4 knows the intake is full from the intake motor current instead (VisionPickupAction).

        flowerMech.getServo().setPosition(FlowerMech.UP_POS);
        // Camera for trip 4: every ball it sees goes into SharedData.getBallInformation() (field mm).
        SharedData.resetBallInformation();
        ballVision = BallVision.start(hardwareMap, ballDetector, false);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        // ++++++++++++++++++++++++++++TRIP 0+++++++++++++++++++++++++++++++++++++++

        ShooterRun trip0ShooterRun = new ShooterRun(opModeUtilities,shooter, ShooterConfig.TARGET_POINT_1,ROBOT_START_POS.toPoint());
        trip0ShooterRun.setName("trip0ShooterRun");
        threeTipAllianceAuto.addAction(trip0ShooterRun);

        ShootAllAction trip0ShootAllAction = new ShootAllAction(turret,stopper,intake,shooter,shooterRun,turretAutoAlign);
        trip0ShootAllAction.setName("trip0ShootAllAction");
        trip0ShootAllAction.setTargetPoint(new Point(ShooterConfig.TARGET_POINT_1.getX(), ShooterConfig.TARGET_POINT_1.getY()));
        trip0ShootAllAction.setShooterReadyTimeoutMs(3500);
        threeTipAllianceAuto.addAction(trip0ShootAllAction);

        IntakeModuleLower trip0IntakeModuleLowerFront = new IntakeModuleLower(intake.getModule(IntakeSide.FRONT));
        trip0IntakeModuleLowerFront.setName("intakeModuleLowerFront");
        threeTipAllianceAuto.addAction(trip0IntakeModuleLowerFront);

        IntakeFullAction trip0IntakeFullAction = new IntakeFullAction(stopper,intake,4000, IntakeConfig.intakePower);
        trip0IntakeFullAction.setName("trip0IntakeFullAction");
        threeTipAllianceAuto.addAction(trip0IntakeFullAction);

        IPurePursuitAction trip0GoToGarden = new AdaptivePurePursuitAction(driveTrain);
        trip0GoToGarden.setName("tripGoToGarden");
        trip0GoToGarden.setDependentActions(trip0ShootAllAction, trip0IntakeModuleLowerFront);
        threeTipAllianceAuto.addAction(trip0GoToGarden);

        WaitAction trip0WaitAction = new WaitAction(5000);
        trip0WaitAction.setName("trip0WaitForHiveToTip");
        trip0WaitAction.setDependentActions(trip0GoToGarden);
        threeTipAllianceAuto.addAction(trip0WaitAction);

        





    }
}
