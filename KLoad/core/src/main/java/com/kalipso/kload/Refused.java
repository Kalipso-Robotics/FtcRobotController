package com.kalipso.kload;

/** A bundle was turned away. The message is written for the person who pressed deploy. */
public final class Refused extends Exception {
    private static final long serialVersionUID = 1L;

    public Refused(String reason) {
        super(reason);
    }
}
