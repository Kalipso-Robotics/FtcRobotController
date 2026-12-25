package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Random;

public class RandomPathTest {
    @Test
    public void everyRandomPathIsFiniteAndContinuous() {
        Random random = new Random(20261225);
        for (int n = 0; n < 500; n++) {
            Path path = RandomPath.next(random);
            Pose2d last = path.start();
            int index = 0;
            for (Path.Segment segment : path.segments()) {
                String where = "path " + n + " part " + segment.index;
                assertTrue(where, segment.index == index || segment.index == index + 1);
                index = segment.index;

                double length = 0;
                for (int i = 1; i < segment.poses.size(); i++) {
                    length += segment.poses.get(i - 1).distanceTo(segment.poses.get(i));
                }
                boolean turnsInPlace = segment.poses.size() == 1;
                assertTrue(where, segment.fromRest || !turnsInPlace);
                assertEquals(where, 0, last.distanceTo(segment.poses.get(0)), 0.04);
                if (!turnsInPlace) {
                    assertEquals(where, 0, Heading.turn(last.heading, segment.poses.get(0).heading), 2e-3);
                }
                // The most a blend and a rule can each turn is half a turn, plus 1/2 rad per inch in a tight bend.
                double steepest = Math.PI / Math.min(12, length) + Math.PI / length + 0.5;
                for (Pose2d pose : segment.poses) {
                    assertTrue(where, Math.abs(pose.x) < 1e4 && Math.abs(pose.y) < 1e4 && Math.abs(pose.heading) < 1e3);
                    double gap = last.distanceTo(pose);
                    assertTrue(where + " gap " + gap, gap <= 1.02);
                    double turn = Math.abs(Heading.turn(last.heading, pose.heading));
                    assertTrue(where + " turned " + turn, turnsInPlace || turn <= steepest * Math.max(gap, 0.01));
                    last = pose;
                }
            }
            assertSame(path.segments().isEmpty() ? path.start() : last, path.end());
        }
    }
}
