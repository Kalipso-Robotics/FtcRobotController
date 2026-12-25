package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time.FakeClock;

import java.util.ArrayList;
import java.util.List;

/** Rolls dead wheels by moving each one's contact point over the field in tiny steps. */
final class RollingRobot {
    private static final int SUBSTEPS = 200;

    final FakeClock clock = new FakeClock();
    Pose2d pose = new Pose2d(0, 0, 0);
    /** Robot frame. */
    private ChassisSpeeds speeds = ChassisSpeeds.ZERO;
    private final List<Contact> contacts = new ArrayList<>();

    private static final class Contact {
        double x;
        double y;
        double angle;
        double rolled;
    }

    Wheel wheel(double x, double y, double angle) {
        return new Wheel(x, y, angle, encoder(x, y, angle));
    }

    Wheel forward(double y) {
        return Wheel.forward(y, encoder(1.7, y, 0));
    }

    Wheel strafe(double x) {
        return Wheel.strafe(x, encoder(x, -0.9, Math.PI / 2));
    }

    private Encoder encoder(double x, double y, double angle) {
        Contact contact = new Contact();
        contact.x = x;
        contact.y = y;
        contact.angle = angle;
        contacts.add(contact);
        return () -> contact.rolled;
    }

    /** Drives at a steady robot-frame speed, updating the localizer once per loop. */
    void drive(Localizer localizer, ChassisSpeeds speeds, int loops, double loopMillis) {
        for (int i = 0; i < loops; i++) {
            move(speeds, loopMillis);
            localizer.update();
        }
    }

    void move(ChassisSpeeds speeds, double millis) {
        this.speeds = speeds;
        double dt = millis / 1000 / SUBSTEPS;
        for (int i = 0; i < SUBSTEPS; i++) {
            double middle = pose.heading + speeds.omega * dt / 2;
            double dx = (speeds.vx * Math.cos(middle) - speeds.vy * Math.sin(middle)) * dt;
            double dy = (speeds.vx * Math.sin(middle) + speeds.vy * Math.cos(middle)) * dt;
            Pose2d next = new Pose2d(pose.x + dx, pose.y + dy, pose.heading + speeds.omega * dt);
            for (Contact contact : contacts) {
                contact.rolled += (fieldX(next, contact) - fieldX(pose, contact)) * Math.cos(middle + contact.angle)
                        + (fieldY(next, contact) - fieldY(pose, contact)) * Math.sin(middle + contact.angle);
            }
            pose = next;
        }
        clock.advanceMillis(millis);
    }

    ChassisSpeeds fieldVelocity() {
        return speeds.robotToField(pose.heading);
    }

    private static double fieldX(Pose2d robot, Contact contact) {
        return robot.x + contact.x * Math.cos(robot.heading) - contact.y * Math.sin(robot.heading);
    }

    private static double fieldY(Pose2d robot, Contact contact) {
        return robot.y + contact.x * Math.sin(robot.heading) + contact.y * Math.cos(robot.heading);
    }
}
