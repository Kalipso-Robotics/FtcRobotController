package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities;

public class ActionResult<T> {
    private T value;

    public ActionResult(T value) { this.value = value; }

    public T get() { return value; }
    public void set(T value) { this.value = value; }
}
