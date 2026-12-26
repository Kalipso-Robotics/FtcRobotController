package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time.FakeClock;

import org.junit.Test;

import java.lang.reflect.Proxy;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;

public class PinpointLocalizerTest {
    private static final int READY = 1;
    private static final int CALIBRATING = 2;
    private static final int NO_X_POD = 4;
    private static final int NO_Y_POD = 8;
    private static final int IMU_RUNAWAY = 16;

    private byte[] registers = new byte[40];
    private final I2cDeviceSynchSimple i2c = (I2cDeviceSynchSimple) Proxy.newProxyInstance(
            I2cDeviceSynchSimple.class.getClassLoader(), new Class<?>[]{I2cDeviceSynchSimple.class},
            (proxy, method, args) -> method.getName().equals("read") ? registers : null);
    private final GoBildaPinpointDriver driver = new GoBildaPinpointDriver(i2c, true);
    private final FakeClock clock = new FakeClock();
    private final PinpointLocalizer localizer = new PinpointLocalizer(driver, clock);

    private void read(int status, Pose2d inches, ChassisSpeeds inchesPerSecond) {
        registers = ByteBuffer.allocate(40).order(ByteOrder.LITTLE_ENDIAN)
                .putInt(status).putInt(700).putInt(0).putInt(0)
                .putFloat((float) (inches.x * 25.4)).putFloat((float) (inches.y * 25.4))
                .putFloat((float) inches.heading)
                .putFloat((float) (inchesPerSecond.vx * 25.4)).putFloat((float) (inchesPerSecond.vy * 25.4))
                .putFloat((float) inchesPerSecond.omega).array();
        localizer.update();
    }

    private void assertPose(double x, double y, double heading) {
        assertEquals(x, localizer.pose().x, 1e-4);
        assertEquals(y, localizer.pose().y, 1e-4);
        assertEquals(heading, localizer.pose().heading, 1e-4);
    }

    private void assertVelocity(double vx, double vy, double omega) {
        assertEquals(vx, localizer.fieldVelocity().vx, 1e-4);
        assertEquals(vy, localizer.fieldVelocity().vy, 1e-4);
        assertEquals(omega, localizer.fieldVelocity().omega, 1e-4);
    }

    @Test
    public void setPoseTurnsTheSensorsAxesOntoTheField() {
        read(READY, new Pose2d(3, 4, 0), ChassisSpeeds.ZERO);
        localizer.setPose(new Pose2d(50, 20, Math.PI / 2));
        assertPose(50, 20, Math.PI / 2);
        read(READY, new Pose2d(13, 6, 0.5), new ChassisSpeeds(30, 5, 1));
        assertPose(48, 30, Math.PI / 2 + 0.5);
        assertVelocity(-5, 30, 1);
    }

    @Test
    public void aFailedReadKeepsThePoseAndTheVelocity() {
        read(READY, new Pose2d(0, 0, 0), ChassisSpeeds.ZERO);
        read(READY, new Pose2d(10, 0, 0), new ChassisSpeeds(40, 0, 0));
        registers = new byte[40];
        localizer.update();
        assertEquals(DeviceStatus.FAULT_BAD_READ, driver.getDeviceStatus());
        assertPose(10, 0, 0);
        assertVelocity(40, 0, 0);
        read(READY, new Pose2d(12, 0, 0), new ChassisSpeeds(40, 0, 0));
        assertPose(12, 0, 0);
    }

    @Test
    public void anUnpluggedPinpointHasNoVelocityUntilItIsBack() {
        read(READY, new Pose2d(10, 0, 0), new ChassisSpeeds(40, 0, 0));
        registers = new byte[40];
        clock.advanceMillis(90);
        localizer.update();
        assertVelocity(40, 0, 0);
        clock.advanceMillis(20);
        localizer.update();
        assertTrue(Double.isNaN(localizer.fieldVelocity().vx));
        read(READY, new Pose2d(12, 0, 0), new ChassisSpeeds(5, 0, 0));
        assertPose(2, 0, 0);
        assertVelocity(5, 0, 0);
    }

    @Test
    public void aMissingPodOrABrokenGyroIsNotAReading() {
        for (int fault : new int[]{NO_X_POD, NO_Y_POD, NO_X_POD | NO_Y_POD, IMU_RUNAWAY}) {
            read(READY, new Pose2d(0, 0, 0), ChassisSpeeds.ZERO);
            localizer.setPose(new Pose2d(10, 0, 0));
            clock.advanceMillis(110);
            read(READY | fault, new Pose2d(5, 0, 1), ChassisSpeeds.ZERO);
            assertPose(10, 0, 0);
            assertTrue("fault " + fault, Double.isNaN(localizer.fieldVelocity().vx));
        }
    }

    @Test
    public void resettingThePinpointDoesNotMoveTheRobot() {
        read(READY, new Pose2d(10, 0, 1), new ChassisSpeeds(40, 0, 0));
        localizer.setPose(new Pose2d(70, 70, 0));
        read(CALIBRATING, new Pose2d(0, 0, 0), ChassisSpeeds.ZERO);
        assertTrue("a restart is not a robot at rest", Double.isNaN(localizer.fieldVelocity().vx));
        read(READY, new Pose2d(0, 0, 0), ChassisSpeeds.ZERO);
        assertPose(70, 70, 0);
        read(READY, new Pose2d(0, 5, 0), ChassisSpeeds.ZERO);
        assertPose(70, 75, 0);
    }
}
