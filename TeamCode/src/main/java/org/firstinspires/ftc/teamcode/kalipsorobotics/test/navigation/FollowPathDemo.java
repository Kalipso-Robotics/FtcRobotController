package org.firstinspires.ftc.teamcode.kalipsorobotics.test.navigation;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.FollowPathAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.KalipsoFollower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Follower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Drives three paths with the pursuit package: a square, an S-curve that turns 90 degrees while
 * it drives, and a line back to the start whose end pose is held until STOP. Push the robot at
 * the end and it should come back. Needs about 1.3 m forward and 1.3 m to the left.
 */
@Autonomous(name = "Follow Path Demo", group = "Tuning")
public class FollowPathDemo extends KOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        super.initializeRobot();
        DriveTrain.setInstanceNull();
        DriveTrain driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule.setInstanceNull();
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        ExecutorService executorService = Executors.newSingleThreadExecutor();
        OpModeUtilities.startOdometry(opModeUtilities, executorService, driveTrain, imuModule, new Position(0, 0, 0));

        Follower follower = KalipsoFollower.create(hardwareMap);
        FollowPathAction[] paths = {
                new FollowPathAction(follower)
                        .addPoint(0, 0, 0).addPoint(600, 0, 0).addPoint(600, 600, 0).addPoint(0, 600, 0).addPoint(0, 0, 0),
                new FollowPathAction(follower)
                        .addPoint(0, 0, 0).addPoint(600, 0, 0).addPoint(600, 600, 45).addPoint(1200, 600, 90),
                new FollowPathAction(follower)
                        .addPoint(1200, 600, 90).addPoint(0, 0, 0).setHoldEnd(true)};
        String[] names = {"square", "S-curve with turn", "back to start, holding"};

        waitForStart();
        int index = 0;
        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            if (index < paths.length) {
                paths[index].updateCheckDone();
                if (paths[index].getIsDone()) {
                    index++;
                }
            } else {
                follower.periodic();
            }
            telemetry.addLine(index < paths.length ? "Path: " + names[index] : "Holding the end. Push the robot.");
            telemetry.addLine("Pose: " + SharedData.getOdometryWheelIMUPosition().toCompactString());
            telemetry.update();
        }
        follower.stop();
        OpModeUtilities.shutdownExecutorService(executorService);
        cleanupRobot();
    }
}
