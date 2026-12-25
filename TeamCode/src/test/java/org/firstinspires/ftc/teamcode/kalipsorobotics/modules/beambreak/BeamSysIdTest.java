package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamSysId.Event;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamSysId.Result;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamSysId.Trial;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** The recordings are from BallCountTest_2026_12_24__19_24_03_863, cut off after b=. One ball each. */
public class BeamSysIdTest {
    private static final String[][] FRONT = {
            {"t=2934916.9 gap=7.3 m=0 f=1 b=1", "t=2935102.3 gap=7.8 m=1 f=1 b=1", "t=2935109.1 gap=6.8 m=2 f=1 b=1",
                    "t=2935150.3 gap=6.1 m=0 f=1 b=1", "t=2936660.2 gap=9.6 m=0 f=0 b=1"},
            {"t=2940159.3 gap=10.5 m=0 f=1 b=1", "t=2941550.9 gap=9.1 m=1 f=1 b=1", "t=2941557.0 gap=6.1 m=3 f=1 b=1",
                    "t=2941567.2 gap=10.2 m=2 f=1 b=1", "t=2941595.4 gap=8.7 m=0 f=1 b=1", "t=2942670.1 gap=5.8 m=0 f=0 b=1"},
            {"t=2944786.1 gap=6.6 m=0 f=1 b=1", "t=2945827.2 gap=10.3 m=2 f=1 b=1", "t=2945833.5 gap=6.3 m=0 f=1 b=1",
                    "t=2947272.2 gap=8.9 m=0 f=0 b=1"},
            {"t=2948749.4 gap=8.0 m=0 f=1 b=1", "t=2950904.9 gap=9.3 m=1 f=1 b=1", "t=2950918.2 gap=13.3 m=0 f=1 b=1",
                    "t=2951501.5 gap=9.7 m=0 f=0 b=1"}};
    private static final String[][] BACK = {
            {"t=2967624.7 gap=14.1 m=0 f=1 b=1", "t=2968241.5 gap=9.7 m=8 f=1 b=1", "t=2968259.4 gap=17.9 m=12 f=1 b=1",
                    "t=2968270.9 gap=11.6 m=8 f=1 b=1", "t=2968280.3 gap=9.4 m=0 f=1 b=1", "t=2969394.9 gap=9.9 m=0 f=0 b=1"},
            {"t=2970707.3 gap=5.5 m=0 f=1 b=1", "t=2973395.2 gap=8.6 m=4 f=1 b=1", "t=2973408.3 gap=13.1 m=12 f=1 b=1",
                    "t=2973432.5 gap=9.1 m=0 f=1 b=1", "t=2973438.2 gap=5.6 m=8 f=1 b=1", "t=2973447.7 gap=9.6 m=0 f=1 b=1",
                    "t=2976766.0 gap=9.9 m=0 f=0 b=1"},
            {"t=2978030.4 gap=7.2 m=0 f=1 b=1", "t=2979077.8 gap=9.1 m=4 f=1 b=1", "t=2979096.0 gap=7.6 m=12 f=1 b=1",
                    "t=2979106.0 gap=10.0 m=0 f=1 b=1", "t=2979145.9 gap=12.6 m=8 f=1 b=1", "t=2979151.6 gap=5.7 m=0 f=1 b=1",
                    "t=2982672.5 gap=8.6 m=0 f=0 b=1"},
            {"t=2983638.1 gap=6.4 m=0 f=1 b=1", "t=2984669.1 gap=5.6 m=4 f=1 b=1"}}; // stopped in the beam
    /** What came next: the last back ball leaves the beam again. */
    private static final String[] PARKED_BALL_OUT = {"t=2989197.6 gap=5.9 m=4 f=0 b=0", "t=2989293.4 gap=8.9 m=0 f=0 b=0",
            "t=2989974.9 gap=11.7 m=0 f=-1 b=0"};

    private static List<Event> events(String... lines) {
        List<Event> events = new ArrayList<>();
        for (String line : lines) {
            events.add(Event.parse(line));
        }
        return events;
    }

    private static List<Trial> realSingles() {
        List<Trial> trials = new ArrayList<>();
        for (String[] ball : FRONT) {
            trials.add(Trial.in(1, 0, events(ball)));
        }
        for (String[] ball : BACK) {
            trials.add(Trial.in(0, 1, events(ball)));
        }
        return trials;
    }

    /** Front beams while intaking, from {ms, mask} pairs: each mask holds for that long. */
    private static List<Event> front(double... msAndMask) {
        List<Event> events = new ArrayList<>();
        double timeMs = 0;
        for (int i = 0; i < msAndMask.length; i += 2) {
            events.add(new Event(timeMs, 5, (int) msAndMask[i + 1], 1, 1));
            timeMs += msAndMask[i];
        }
        return events;
    }

    private static boolean warnsAbout(Result result, String... words) {
        for (String warning : result.warnings) {
            boolean hasAll = true;
            for (String word : words) {
                hasAll &= warning.contains(word);
            }
            if (hasAll) {
                return true;
            }
        }
        return false;
    }

    @Test
    public void parse_readsBeamLinesOnly() {
        Event event = Event.parse("t=2968259.4 gap=17.9 m=12 f=1 b=-1 c=0 front=[..] back=[XX] prevMs=17.9 raw=HHLL stopper=0 fail=0");
        assertEquals(2968259.4, event.timeMs, 1e-6);
        assertEquals(17.9, event.gapMs, 1e-6);
        assertEquals(12, event.mask);
        assertEquals(1, event.frontDirection);
        assertEquals(-1, event.backDirection);
        assertNull(Event.parse("event=motor t=2930388.4 frontMA=1658 backMA=0 frontRPS=0.19 backRPS=-0.00 frontPower=1.00 backPower=1.00 real=0 count=0"));
        assertNull(Event.parse("event=real real=1 count=1 t=2937013.5"));
    }

    @Test
    public void realSingles_areAllRight_alsoWhenLeftOut() {
        Result result = BeamSysId.fit(realSingles());
        assertEquals(4, result.front.trials);
        assertEquals(4, result.front.right);
        assertEquals(4, result.front.rightLeftOut);
        assertEquals(4, result.back.trials);
        assertEquals(4, result.back.right);
        assertEquals(4, result.back.rightLeftOut);
        assertEquals("the front needs both beams", 3, result.front.beams);
        assertTrue("above the 39.9 ms clear inside one ball", result.back.mergeInMs > 39.9);
        assertTrue("no balls close together, so no reason to go far above it", result.back.mergeInMs < 90);
        assertTrue(result.warnings.toString(), warnsAbout(result, "frontOuterBeam missed", "1 of 4"));
        assertTrue(result.warnings.toString(), warnsAbout(result, "frontInnerBeam missed", "1 of 4"));
        assertEquals("the ball that stopped before the back inner beam is no miss: " + result.warnings, 2, result.warnings.size());
    }

    @Test
    public void touchingBalls_keepTheMergeTimeBetweenHoleAndGap() {
        List<Trial> trials = realSingles();
        trials.add(Trial.in(3, 0, front(100, 0, 20, 1, 8, 0, 10, 2, 25, 0, 30, 3, 25, 0, 30, 3, 500, 0)));
        Result result = BeamSysId.fit(trials);
        assertEquals(5, result.front.right);
        assertTrue("" + result.front.mergeInMs, result.front.mergeInMs > 8 && result.front.mergeInMs < 25);
        assertTrue(result.front.mergeLowMs >= 8 && result.front.mergeHighMs < 25);
    }

    @Test
    public void ballParkedInTheBeam_isNotCountedAgain() {
        List<Trial> trials = realSingles();
        List<Event> events = events("t=2984700.0 gap=5.6 m=4 f=1 b=1", "t=2984790.0 gap=5.6 m=0 f=1 b=1");
        for (String line : BACK[0]) { // a new ball after it
            Event event = Event.parse(line);
            events.add(new Event(event.timeMs + 20_000, event.gapMs, event.mask, 1, 1));
        }
        trials.add(Trial.in(0, 1, events));
        Result result = BeamSysId.fit(trials);
        assertEquals(5, result.back.right);
        assertEquals(5, result.back.trials);
    }

    @Test
    public void ballsGoingOut_fitTheOutMergeTime() {
        // recorded: a ball out the front, with the intake reversing
        List<Event> one = events("t=2991000.0 gap=8.8 m=0 f=-1 b=-1", "t=2991955.7 gap=8.8 m=2 f=-1 b=-1",
                "t=2991961.7 gap=6.1 m=3 f=-1 b=-1", "t=2991969.6 gap=7.9 m=2 f=-1 b=-1", "t=2991979.4 gap=9.8 m=0 f=-1 b=-1");
        // recorded: two blocks 23.3 ms apart at the back
        List<Event> two = events("t=2989996.3 gap=21.4 m=0 f=-1 b=-1", "t=2990066.7 gap=6.4 m=8 f=-1 b=-1",
                "t=2990081.5 gap=8.7 m=12 f=-1 b=-1", "t=2990093.1 gap=11.6 m=0 f=-1 b=-1",
                "t=2990116.4 gap=10.1 m=4 f=-1 b=-1", "t=2990122.6 gap=6.2 m=0 f=-1 b=-1");
        Result result = BeamSysId.fit(Arrays.asList(Trial.out(1, one), Trial.out(2, two)));
        assertEquals(2, result.outRight);
        assertEquals(2, result.outTrials);
        assertTrue("" + result.mergeOutMs, result.mergeOutMs < 23.3);
    }

    @Test
    public void ballsOnTheWrongSide_lookLikeSwappedNames() {
        List<Trial> trials = new ArrayList<>();
        for (String[] ball : FRONT) {
            trials.add(Trial.in(0, 1, events(ball)));
        }
        Result result = BeamSysId.fit(trials);
        assertEquals("a silent side must not score", 0, result.back.right);
        assertTrue(result.warnings.toString(), warnsAbout(result, "frontOuterBeam", "backOuterBeam", "wap"));
        assertEquals("only the cause, not what follows from it: " + result.warnings, 1, result.warnings.size());
    }

    @Test
    public void innerBeamFirst_looksLikeSwappedNames() {
        List<Trial> trials = new ArrayList<>();
        for (int i = 0; i < 4; i++) {
            trials.add(Trial.in(1, 0, front(100, 0, 20, 2, 20, 3, 20, 1, 500, 0)));
        }
        assertTrue(warnsAbout(BeamSysId.fit(trials), "frontOuterBeam", "frontInnerBeam", "wap"));
        assertEquals("three balls are too few to say", 0, BeamSysId.fit(trials.subList(0, 3)).warnings.size());
    }

    @Test
    public void missedBalls_nameTheBeam() {
        List<Trial> trials = new ArrayList<>();
        for (int i = 0; i < 3; i++) {
            trials.add(Trial.in(0, 1, events(BACK[i])));
        }
        trials.add(Trial.in(0, 1, front(100, 0, 30, 4, 500, 0))); // outer only
        trials.add(Trial.in(0, 1, front(100, 0, 500, 0))); // neither
        Result result = BeamSysId.fit(trials);
        assertEquals(4, result.back.right);
        assertTrue(result.warnings.toString(), warnsAbout(result, "backInnerBeam missed", "2 of 5"));
        assertTrue(result.warnings.toString(), warnsAbout(result, "backOuterBeam", "backInnerBeam", "1 of 5"));
    }

    @Test
    public void emptyTrial_showsStuckAndNoisyBeams() {
        Result result = BeamSysId.fit(Arrays.asList(Trial.in(0, 0, front(100, 8, 10, 9, 500, 8))));
        assertTrue(result.warnings.toString(), warnsAbout(result, "backInnerBeam", "blocked"));
        assertTrue(result.warnings.toString(), warnsAbout(result, "frontOuterBeam", "flicker"));
    }

    @Test
    public void slowReads_areReported() {
        List<Trial> trials = new ArrayList<>();
        for (String[] ball : FRONT) {
            List<Event> slow = new ArrayList<>();
            for (Event event : events(ball)) {
                slow.add(new Event(event.timeMs, 20, event.mask, 1, 1));
            }
            trials.add(Trial.in(1, 0, slow));
        }
        assertTrue(warnsAbout(BeamSysId.fit(trials), "20 ms"));
    }
}
