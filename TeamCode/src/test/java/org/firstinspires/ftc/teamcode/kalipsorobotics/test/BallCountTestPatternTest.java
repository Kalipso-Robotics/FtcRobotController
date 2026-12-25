package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class BallCountTestPatternTest {
    private static String pattern(String key, String... frontStates) {
        String pattern = "";
        for (String state : frontStates) {
            pattern = BallCountTest.addState(pattern, "t=1.0 m=0 front=[" + state + "] back=[..] raw=HHHH", key);
        }
        return pattern;
    }

    @Test
    public void showsEachNewStateOnce_andKeepsTheLastEight() {
        assertEquals("..  X.  XX  .X  ..", pattern("front=[", "..", "X.", "X.", "XX", ".X", ".."));
        assertEquals("..", pattern("back=[", "..", "X.", "XX"));
        assertEquals("X.  XX  .X  ..  X.  XX  .X  ..", pattern("front=[", "..", "X.", "XX", ".X", "..", "X.", "XX", ".X", ".."));
    }
}
