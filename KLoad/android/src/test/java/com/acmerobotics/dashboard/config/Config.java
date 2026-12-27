package com.acmerobotics.dashboard.config;

import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;

/** Same as the dashboard's, which ships in its Android part. */
@Retention(RetentionPolicy.RUNTIME)
public @interface Config {
    String value() default "";
}
