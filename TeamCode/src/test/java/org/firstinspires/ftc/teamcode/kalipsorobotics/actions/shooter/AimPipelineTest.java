package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretReady;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry.OctoQuadOdo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterInterpolationDataLookup;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.LoopMonitor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AprilTagCamera;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.Collections;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;

/**
 * The aiming code joined up as in TeleOpRed: startOdometry and runSOTMExecutorService on their real threads, only the
 * hardware is fake. OctoQuad read -> odometry -> SOTM -> turret angle and shot distance.
 * The pods report a speed but the same position, so the right answer stands still while the threads run.
 */
public class AimPipelineTest {
    private static final double SIGN = OctoConfig.MIRROR_BOARD_FRAME ? -1 : 1;
    private static final Point GOAL = SOTMConfig.GOALS[0];

    private volatile double forwardMmS, rightwardMmS;
    private volatile long boardReadMs = 5;
    private volatile boolean boardThrows;
    private final AtomicInteger tagReads = new AtomicInteger();
    private LinearOpMode opMode;
    private final AtomicInteger hubReads = new AtomicInteger(), boardReads = new AtomicInteger();
    private final Set<Thread> turretThreads = ConcurrentHashMap.newKeySet(), shooterThreads = ConcurrentHashMap.newKeySet();
    private final double savedK = SOTMConfig.K, savedKFlywheel = SOTMConfig.K_FLYWHEEL, savedKa = ShooterConfig.kA;
    private final boolean savedStopSpray = SOTMConfig.stopSpray;
    private final boolean savedUseHubImu = OdometryConfig.USE_HUB_IMU;
    private final boolean savedPredict = OdometryConfig.USE_PREDICTED_POSE;
    private final ExecutorService odoExecutor = Executors.newSingleThreadExecutor();
    private final ExecutorService sotmExecutor = Executors.newSingleThreadExecutor();

    private OpModeUtilities utilities;
    private Turret turret;
    private ShooterRun shooterRun;

    private final OctoQuad board = fake(OctoQuad.class, (method, args) -> {
        if (method.equals("getLocalizerStatus")) return OctoQuad.LocalizerStatus.RUNNING;
        if (!method.equals("readLocalizerDataAndAllEncoderData")) return null;
        boardReads.incrementAndGet();
        if (boardThrows) throw new IllegalStateException("board unplugged");
        try {
            Thread.sleep(boardReadMs);
        } catch (InterruptedException stop) {
            Thread.currentThread().interrupt(); // like the SDK, so the odometry thread sees Stop
        }
        OctoQuad.LocalizerDataBlock l = (OctoQuad.LocalizerDataBlock) args[0];
        OctoQuad.EncoderDataBlock e = (OctoQuad.EncoderDataBlock) args[1];
        l.crcOk = e.crcOk = true;
        l.localizerStatus = OctoQuad.LocalizerStatus.RUNNING;
        double s = OctoConfig.VELOCITY_INTERVAL_MS / 1000.0;
        e.velocities[OctoConfig.CH_X] = (short) Math.round(forwardMmS * s * OctoConfig.COUNTS_PER_MM_X);
        e.velocities[OctoConfig.CH_X2] = (short) Math.round(forwardMmS * s * OctoConfig.COUNTS_PER_MM_X2);
        e.velocities[OctoConfig.CH_Y] = (short) Math.round(SIGN * rightwardMmS * s * OctoConfig.COUNTS_PER_MM_Y);
        return null;
    });

    private final IMU hubImu = fake(IMU.class, (method, args) -> {
        switch (method) {
            case "initialize": return true;
            case "getRobotYawPitchRollAngles":
                hubReads.incrementAndGet();
                return new YawPitchRollAngles(AngleUnit.RADIANS, 0, 0, 0, System.nanoTime());
            case "getRobotAngularVelocity":
                hubReads.incrementAndGet();
                return new AngularVelocity(AngleUnit.RADIANS, 0, 0, 0, System.nanoTime());
            default: return null;
        }
    });

    private interface Call { Object on(String method, Object[] args) throws Exception; }

    /** A device that answers with call; anything it returns null for gives 0 / false / null. */
    private static <T> T fake(Class<T> type, Call call) {
        return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, (proxy, method, args) -> {
            if (method.getName().equals("hashCode")) return System.identityHashCode(proxy);
            if (method.getName().equals("equals")) return proxy == args[0];
            Object answer = call.on(method.getName(), args);
            Class<?> r = method.getReturnType();
            if (answer != null || !r.isPrimitive() || r == void.class) return answer;
            if (r == boolean.class) return false;
            return r == double.class ? (Object) 0.0 : r == long.class ? (Object) 0L : (Object) 0;
        }));
    }

    private static Servo servo(Set<Thread> writers) {
        double[] at = {0};
        return fake(Servo.class, (method, args) -> {
            if (method.equals("setPosition")) {
                at[0] = (double) args[0];
                writers.add(Thread.currentThread());
            }
            return method.equals("getPosition") ? at[0] : null;
        });
    }

    private DcMotor motor() {
        double[] power = {0};
        return fake(DcMotorEx.class, (method, args) -> {
            if (method.equals("setPower")) {
                power[0] = (double) args[0];
                shooterThreads.add(Thread.currentThread());
            }
            return method.equals("getPower") ? power[0] : null;
        });
    }

    @Before
    public void build() throws Exception {
        HardwareMap map = new HardwareMap(null, null) {
            @Override public <T> T get(Class<? extends T> type, String name) {
                return type.cast(type == IMU.class ? hubImu : board);
            }
        };
        map.servo.put("turret1", servo(turretThreads));
        map.servo.put("turret2", servo(turretThreads));
        map.servo.put("hood", servo(shooterThreads));
        map.dcMotor.put("shooter1", motor());
        map.dcMotor.put("shooter2", motor());
        opMode = new LinearOpMode() {
            @Override public void runOpMode() {}
        };
        press("isStarted");
        OdometryConfig.USE_PREDICTED_POSE = false; // the expected aims are from the real pose; the prediction test turns it on
        IMUModule.setInstanceNull();
        Turret.setInstanceNull();
        SharedData.setSOTMSolution(null);
        SharedData.setSOTMActiveGoal(0);
        SOTMConfig.K = SOTMConfig.K_FLYWHEEL = 1;
        utilities = new OpModeUtilities(map, opMode, null);
    }

    @After
    public void stop() throws Exception {
        odoExecutor.shutdownNow();
        sotmExecutor.shutdownNow();
        assertTrue(odoExecutor.awaitTermination(3, TimeUnit.SECONDS));
        assertTrue(sotmExecutor.awaitTermination(3, TimeUnit.SECONDS));
        SOTMConfig.ENABLED = true;
        SOTMConfig.K = savedK;
        SOTMConfig.K_FLYWHEEL = savedKFlywheel;
        SOTMConfig.stopSpray = savedStopSpray;
        ShooterConfig.kA = savedKa;
        OdometryConfig.USE_HUB_IMU = savedUseHubImu;
        OdometryConfig.USE_PREDICTED_POSE = savedPredict;
        SharedData.setSOTMSolution(null);
        SharedData.resetRawSensors();
        SharedData.resetOdometryWheelIMUPosition();
        OctoQuadOdo.setInstanceNull();
        IMUModule.setInstanceNull();
        Turret.setInstanceNull();
    }

    /** What START ("isStarted") and STOP ("stopRequested") do. */
    private void press(String field) throws Exception {
        Field f = null;
        for (Class<?> c = opMode.getClass(); f == null; c = c.getSuperclass()) {
            try { f = c.getDeclaredField(field); } catch (NoSuchFieldException e) { /* look higher */ }
        }
        f.setAccessible(true);
        f.set(opMode, true);
    }

    /** Facing +x, 1500 mm short of the goal in x and 700 mm to its side. */
    private void run(boolean compare) throws Exception {
        Position at = new Position(GOAL.getX() - 1500, GOAL.getY() - 700, 0);
        turret = Turret.getInstance(utilities);
        shooterRun = new ShooterRun(utilities, new Shooter(utilities), GOAL);
        turretThreads.clear(); // building them writes once from this thread
        shooterThreads.clear();
        OpModeUtilities.startOdometry(utilities, odoExecutor, null, IMUModule.getInstance(utilities), at, compare);
        OpModeUtilities.runSOTMExecutorService(sotmExecutor, new SOTM(utilities), new TurretAutoAlign(utilities, turret, GOAL), shooterRun);
        Thread.sleep(600);
    }

    /** Where a ball shot now lands, relative to the goal: along the turret for the shot distance, plus the robot's own motion. */
    private double missMm(double turretRad, double stillTurretRad, double vx, double vy) {
        double lx = GOAL.getX() - 1500 + TurretConfig.ROBOT_REL_TURRET_POINT.getX();
        double ly = GOAL.getY() - 700 + TurretConfig.ROBOT_REL_TURRET_POINT.getY();
        double heading = Math.atan2(GOAL.getY() - ly, GOAL.getX() - lx) + turretRad - stillTurretRad;
        double d = shooterRun.getDistanceMM(), t = new ShooterInterpolationDataLookup().timeOfFlightMS(d);
        return Math.hypot(lx + d * Math.cos(heading) + vx * t - GOAL.getX(), ly + d * Math.sin(heading) + vy * t - GOAL.getY());
    }

    @Test
    public void movingShotLandsOnTheGoal_andSwitchesWorkLive() throws Exception {
        forwardMmS = 500;
        rightwardMmS = 600;
        run(false);
        double led = turret.getAngleRad(), ledDistance = shooterRun.getDistanceMM();
        SOTMConfig.ENABLED = false; // like a Dashboard edit, while the threads run
        Thread.sleep(300);
        double still = turret.getAngleRad(), realDistance = shooterRun.getDistanceMM();
        double missOff = missMm(still, still, 0.5, 0.6);
        assertEquals("K = 0 uses the real distance", Math.hypot(1500 - TurretConfig.ROBOT_REL_TURRET_POINT.getX(),
                700 - TurretConfig.ROBOT_REL_TURRET_POINT.getY()), realDistance, 2);
        assertTrue("without the lead it must miss, was " + missOff, missOff > 200);
        SOTMConfig.ENABLED = true;
        SOTMConfig.K = 0; // the other way to turn it off
        Thread.sleep(300);
        assertEquals(still, turret.getAngleRad(), Math.toRadians(0.5));

        SOTMConfig.K = 1;
        Thread.sleep(300);
        assertEquals(led, turret.getAngleRad(), Math.toRadians(0.5));
        assertEquals(ledDistance, shooterRun.getDistanceMM(), 2);
        double missOn = missMm(led, still, 0.5, 0.6);
        assertTrue("with the lead it must land near the goal, was " + missOn, missOn < 75);

        SOTMConfig.K_FLYWHEEL = 0; // the turret keeps its lead, the flywheel goes back to the real distance
        Thread.sleep(300);
        assertEquals(led, turret.getAngleRad(), Math.toRadians(0.5));
        assertEquals(realDistance, shooterRun.getDistanceMM(), 2);
    }

    /** The turret and the flywheel both aim from the predicted pose, and go back live. SOTM is off. */
    @Test
    public void predictedPoseMovesTheTurretAndTheShooter() throws Exception {
        boolean saved = OdometryConfig.USE_PREDICTED_POSE;
        SOTMConfig.ENABLED = false;
        OdometryConfig.USE_PREDICTED_POSE = true;
        try {
            forwardMmS = 1000;
            rightwardMmS = 800;
            run(false);
            double ahead = OdometryConfig.PREDICTION_MS / 1000;
            double dx = 1500 - TurretConfig.ROBOT_REL_TURRET_POINT.getX(), dy = 700 - TurretConfig.ROBOT_REL_TURRET_POINT.getY();
            double aimedDeg = turret.getAngleDeg();
            assertEquals("for the aim log", shooterRun.getTargetRPS(), SharedData.getShooterTargetRPS(), 0.01);
            assertEquals("the turret has had time to arrive", aimedDeg, turret.getEstimatedAngleDeg(), 0.5);
            assertEquals(Math.hypot(dx - 1000 * ahead, dy - 800 * ahead), shooterRun.getDistanceMM(), 2);
            OdometryConfig.USE_PREDICTED_POSE = false;
            Thread.sleep(300);
            assertEquals(Math.hypot(dx, dy), shooterRun.getDistanceMM(), 2);
            double leadDeg = Math.toDegrees(Math.atan2(dy - 800 * ahead, dx - 1000 * ahead) - Math.atan2(dy, dx));
            assertEquals(leadDeg, aimedDeg - turret.getAngleDeg(), 0.3);
        } finally {
            OdometryConfig.USE_PREDICTED_POSE = saved;
        }
    }

    /** A shot at the other Cell must wait for the turret, not go on the "aligned" left over from the Cell before. */
    @Test
    public void turretReadyWaitsAfterASwitchToTheOtherCell() throws Exception {
        SOTMConfig.ENABLED = false;
        SharedData.setOdometryWheelIMUPosition(new Position(GOAL.getX() - 1500, FieldConfig.FIELD_MM / 2, 0));
        turret = Turret.getInstance(utilities);
        TurretAutoAlign aim = new TurretAutoAlign(utilities, turret, ShooterConfig.TARGET_POINT_1);
        waitUntilAligned(aim);

        aim.setTargetPoint(new Point(ShooterConfig.TARGET_POINT_1.getX(), ShooterConfig.TARGET_POINT_1.getY()));
        assertTrue("a new Point for the same Cell changes nothing", aim.isWithinRange());

        aim.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        TurretReady ready = new TurretReady(aim);
        ready.updateCheckDone(); // ShootAllAction: same loop as the switch, before the turret's own update
        assertFalse("went on the old Cell's answer", ready.getIsDone());
        aim.updateCheckDone();
        ready.updateCheckDone();
        assertFalse("still swinging", ready.getIsDone());
        waitUntilAligned(aim);
        ready.updateCheckDone();
        assertTrue(ready.getIsDone());
        assertFalse(ready.timedOut());

        aim.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        aim.stop();
        TurretReady stopped = new TurretReady(aim);
        stopped.updateCheckDone();
        assertTrue("a stopped turret does not hold up the shot", stopped.getIsDone());
    }

    private static void waitUntilAligned(TurretAutoAlign aim) throws Exception {
        long deadline = System.currentTimeMillis() + 2500;
        do {
            aim.updateCheckDone();
            Thread.sleep(5);
        } while (!aim.isWithinRange() && System.currentTimeMillis() < deadline);
        assertTrue("aligned", aim.isWithinRange());
    }

    /** Whether anything asked for the robot velocity of the latest odometry read. */
    private static boolean velocityWorkedOut() throws Exception {
        Field latest = SharedData.class.getDeclaredField("shotMotion");
        latest.setAccessible(true);
        Object read = latest.get(null);
        Field motion = read.getClass().getDeclaredField("motion");
        motion.setAccessible(true);
        return motion.get(read) != null;
    }

    @Test
    public void allOff_noVelocityMath_stillAims_andTurnsOnLive() throws Exception {
        rightwardMmS = 800;
        SOTMConfig.K = 0;
        ShooterConfig.kA = 0;
        run(false);
        int before = boardReads.get();
        for (int i = 0; i < 100; i++) {
            assertFalse("velocity worked out with everything off", velocityWorkedOut());
            Thread.sleep(3);
        }
        assertTrue("odometry kept running", boardReads.get() - before > 10);
        double still = turret.getAngleDeg();
        assertEquals(Math.hypot(1500 - TurretConfig.ROBOT_REL_TURRET_POINT.getX(), 700 - TurretConfig.ROBOT_REL_TURRET_POINT.getY()),
                shooterRun.getDistanceMM(), 2);
        assertTrue("flywheel still has a target", shooterRun.getTargetRPS() > 0);

        SOTMConfig.K = 1;
        Thread.sleep(300);
        assertNotNull(SOTM.usableSolution());
        assertTrue("leads again, moved " + (turret.getAngleDeg() - still), Math.abs(turret.getAngleDeg() - still) > 3);
        SOTMConfig.K = 0;
        Thread.sleep(300);
        assertEquals("and back", still, turret.getAngleDeg(), 0.5);
    }

    /** The lag estimate stands still while the shot guard is off. Turned on, it must not report that whole time as lag. */
    @Test
    public void shotGuardTurnedOnLive_seesOnlyNewSwings() throws Exception {
        SOTMConfig.stopSpray = false;
        run(false);
        SOTMConfig.stopSpray = true;
        assertEquals(0, turret.getLagDeg(), 1);
        double from = turret.getAngleDeg();
        sotmExecutor.shutdownNow(); // the test moves the turret from here
        assertTrue(sotmExecutor.awaitTermination(3, TimeUnit.SECONDS));
        turret.setAngleDeg(from - 60);
        assertEquals(60, turret.getLagDeg(), 10);
    }

    /** The turret jumped when odometry was slower than the old limits: speed read as 0, solutions expired after 100 ms. */
    @Test
    public void slowOdometryDoesNotShakeTheTurretOrDropSotm() throws Exception {
        boardReadMs = 120;
        rightwardMmS = 800;
        run(false);
        double first = turret.getAngleDeg();
        for (int i = 0; i < 80; i++) {
            Thread.sleep(10);
            assertNotNull("SOTM dropped out", SOTM.usableSolution());
            assertEquals(0.8, Math.hypot(SharedData.getShotMotion().vx, SharedData.getShotMotion().vy), 0.02);
            assertEquals("turret jumped", first, turret.getAngleDeg(), 0.5);
        }
    }

    @Test
    public void oneThreadDrivesTheTurretAndTheShooter() throws Exception {
        rightwardMmS = 800;
        run(false);
        assertEquals("one thread writes the shooter", 1, shooterThreads.size());
        assertEquals("the turret uses the same one", shooterThreads, turretThreads);
    }

    @Test
    public void hubImuIsNeverRead_andTheHeadingStillWorks() throws Exception {
        run(false);
        assertTrue("odometry must be running", boardReads.get() > 10);
        assertEquals(0, hubReads.get());
        assertEquals(0, SharedData.getOdometryWheelIMUPosition().getTheta(), 1e-6);
    }

    @Test
    public void hubImuSwitchBringsItBack() throws Exception {
        OdometryConfig.USE_HUB_IMU = true;
        run(false);
        assertTrue(hubReads.get() > 10);
    }

    /** Odometry is the first in line for a core, so a board that fails at once must not keep it busy. */
    @Test
    public void aFailingBoardNeitherSpinsNorEndsTheThread() throws Exception {
        run(false);
        boardThrows = true;
        int before = boardReads.get();
        long startNanos = System.nanoTime();
        Thread.sleep(300);
        double ms = (System.nanoTime() - startNanos) / 1e6;
        int failed = boardReads.get() - before;
        assertTrue("still trying, " + failed, failed > 10);
        assertTrue("napping between tries, " + failed, failed <= 2 * ms);
        boardThrows = false;
        forwardMmS = 700;
        Thread.sleep(200);
        assertEquals("works again when the board does", 0.7, SharedData.getShotMotion().vx, 0.02);
    }

    private void runAim(ExecutorService executor, Action... actions) {
        OpModeUtilities.runSOTMExecutorService(executor, new SOTM(utilities), actions);
    }

    @Test
    public void oneBrokenActionDoesNotStopTheNext_andADeadThreadShows() throws Exception {
        AtomicInteger passes = new AtomicInteger();
        AtomicReference<RuntimeException> exception = new AtomicReference<>(new IllegalStateException("broken"));
        AtomicReference<Error> error = new AtomicReference<>();
        Action broken = new Action() {
            @Override protected void update() {
                if (error.get() != null) throw error.get();
                if (exception.get() != null) throw exception.get();
            }
        };
        Action next = new Action() {
            @Override protected void update() {
                passes.incrementAndGet();
            }
        };
        runAim(sotmExecutor, broken, next);
        Thread.sleep(300);
        assertTrue("the next action keeps running, " + passes.get(), passes.get() > 5);
        assertFalse(LoopMonitor.statusLine(), LoopMonitor.statusLine().contains("DEAD"));

        error.set(new NoSuchMethodError("bad push"));
        Thread.sleep(100);
        assertTrue(LoopMonitor.statusLine(), LoopMonitor.statusLine().contains("Aim DEAD"));
    }

    @Test
    public void driverStationShowsAStuckThreadAndWhySotmIsNotLeading() throws Exception {
        run(false);
        assertTrue(SOTM.statusText(), SOTM.statusText().startsWith("ON"));
        assertFalse(LoopMonitor.statusLine(), LoopMonitor.statusLine().contains("STUCK"));
        boardReadMs = 3000; // the board hangs
        Thread.sleep(800);
        assertTrue(LoopMonitor.statusLine(), LoopMonitor.statusLine().contains("Odometry STUCK"));
        assertTrue(SOTM.statusText(), SOTM.statusText().startsWith("NOT LEADING"));
        SOTMConfig.K = 0;
        assertEquals("OFF (K = 0)", SOTM.statusText());
    }

    /** STOP alone ends every thread, also in an OpMode that never shuts its executor services down. */
    @Test
    public void everyThreadStopsAtStop() throws Exception {
        ExecutorService tagExecutor = Executors.newSingleThreadExecutor();
        AprilTagCamera camera = fake(AprilTagCamera.class, (method, args) -> {
            if (method.equals("getLatestFrameId")) return (long) tagReads.get(); // always a new frame
            if (!method.equals("getLatestObservations")) return null;
            tagReads.incrementAndGet();
            return Collections.emptyList();
        });
        OpModeUtilities.runAprilTagExecutorService(tagExecutor, new AprilTagDetectionAction(utilities, camera));
        run(false);
        assertTrue(tagReads.get() > 10);
        press("stopRequested");
        for (ExecutorService e : new ExecutorService[]{odoExecutor, sotmExecutor, tagExecutor}) {
            e.shutdown(); // no interrupt: only refuses new work
            assertTrue(e.awaitTermination(1, TimeUnit.SECONDS));
        }
    }

    @Test
    public void odometryComparisonStillReadsTheHubImu() throws Exception {
        run(true);
        assertTrue(hubReads.get() > 10);
    }
}
