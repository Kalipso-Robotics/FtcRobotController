package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OctoConfig;

/**
 * Raw sensor facts as the hardware reports them (spec 004). Published through SharedData.
 *
 * <p><b>Raw means raw: no conversion here.</b> Counts stay counts, the board frame stays the board
 * frame, and no scalar is applied here. Counts → mm and board → robot frame are the consumer's job.
 * What the OctoQuad itself applies before we see a value is noted on each class.
 *
 * <p><b>One writer:</b> the odometry thread only publishes each slot. Samples are immutable, so a
 * new read replaces the whole object. A held sample never changes and is never torn.
 *
 * <p><b>Same-read matching:</b> PodCounts, OctoImu and OctoLocalizer from one board read share
 * {@code seq}. To get same-instant board data, read the slots you need and re-read until their
 * {@code seq} values match. HubImu is a separate read with its own {@code seq}: match it to board data
 * by {@code tNanos}, never by {@code seq}. Don't compare {@code seq} across
 * {@code SharedData.resetRawSensors()}.
 *
 * <p>Common fields: {@code seq} (read number from 1; 0 = EMPTY), {@code tNanos} ({@code System.nanoTime()}
 * at the read, same clock as PositionHistory; 0 = EMPTY), {@code valid} (rule per class; false = EMPTY).
 */
public final class RawSensors {
    private RawSensors() {}

    /**
     * Encoder counts from the 3 odometry pods. Valid when the encoder block's CRC is ok.
     * The board has already applied encoder direction (INVERT_*).
     */
    public static final class PodCounts {
        public static final PodCounts EMPTY = new PodCounts(0, 0, false, 0, 0, 0);

        public final long seq;
        public final long tNanos;
        public final boolean valid;
        /** Right parallel pod (port 0). */
        public final int x;
        /** Perpendicular pod (port 1). */
        public final int y;
        /** Left parallel pod (port 2). */
        public final int x2;

        public PodCounts(long seq, long tNanos, boolean valid, int x, int y, int x2) {
            this.seq = seq;
            this.tNanos = tNanos;
            this.valid = valid;
            this.x = x;
            this.y = y;
            this.x2 = x2;
        }

        /** One encoder block -> sample. Ports from OctoConfig.CH_*; valid = the block's CRC (spec 005). */
        public static PodCounts from(OctoQuad.EncoderDataBlock e, long seq, long tNanos) {
            return new PodCounts(seq, tNanos, e.isDataValid(),
                    e.positions[OctoConfig.CH_X], e.positions[OctoConfig.CH_Y], e.positions[OctoConfig.CH_X2]);
        }

        @Override
        public String toString() {
            return "PodCounts{seq=" + seq + " valid=" + valid + " x=" + x + " y=" + y + " x2=" + x2 + "}";
        }
    }

    /**
     * The OctoQuad's gyro, as reported by its localizer. Board frame, CCW positive. The heading has
     * already been multiplied by IMU_HEADING_SCALAR on the board. Valid when CRC ok and status RUNNING.
     */
    public static final class OctoImu {
        public static final OctoImu EMPTY = new OctoImu(0, 0, false, 0, 0);

        public final long seq;
        public final long tNanos;
        public final boolean valid;
        public final double headingRad;
        public final double turnRateRadS;

        public OctoImu(long seq, long tNanos, boolean valid, double headingRad, double turnRateRadS) {
            this.seq = seq;
            this.tNanos = tNanos;
            this.valid = valid;
            this.headingRad = headingRad;
            this.turnRateRadS = turnRateRadS;
        }

        /** One localizer block -> sample, values as reported. Valid = CRC ok and RUNNING (spec 005). */
        public static OctoImu from(OctoQuad.LocalizerDataBlock l, long seq, long tNanos) {
            return new OctoImu(seq, tNanos, l.isDataValid(), l.heading_rad, l.velHeading_radS);
        }

        @Override
        public String toString() {
            return "OctoImu{seq=" + seq + " valid=" + valid + " h=" + headingRad + " w=" + turnRateRadS + "}";
        }
    }

    /**
     * The board's own position output, without heading (heading's one home is OctoImu). Board frame
     * (y left), whole mm, at the TCP-offset point. Valid when CRC ok and status RUNNING.
     */
    public static final class OctoLocalizer {
        public static final OctoLocalizer EMPTY =
                new OctoLocalizer(0, 0, false, OctoQuad.LocalizerStatus.NOT_INITIALIZED, 0, 0, 0, 0);

        public final long seq;
        public final long tNanos;
        public final boolean valid;
        public final OctoQuad.LocalizerStatus status;
        public final int xMm;
        public final int yMm;
        public final int vxMmS;
        public final int vyMmS;

        public OctoLocalizer(long seq, long tNanos, boolean valid, OctoQuad.LocalizerStatus status,
                             int xMm, int yMm, int vxMmS, int vyMmS) {
            this.seq = seq;
            this.tNanos = tNanos;
            this.valid = valid;
            this.status = status;
            this.xMm = xMm;
            this.yMm = yMm;
            this.vxMmS = vxMmS;
            this.vyMmS = vyMmS;
        }

        /** One localizer block -> sample, values as reported. Valid = CRC ok and RUNNING; null status -> NOT_INITIALIZED. */
        public static OctoLocalizer from(OctoQuad.LocalizerDataBlock l, long seq, long tNanos) {
            OctoQuad.LocalizerStatus status =
                    l.localizerStatus == null ? OctoQuad.LocalizerStatus.NOT_INITIALIZED : l.localizerStatus;
            return new OctoLocalizer(seq, tNanos, l.isDataValid(), status,
                    l.posX_mm, l.posY_mm, l.velX_mmS, l.velY_mmS);
        }

        @Override
        public String toString() {
            return "OctoLocalizer{seq=" + seq + " valid=" + valid + " " + status
                    + " x=" + xMm + " y=" + yMm + " vx=" + vxMmS + " vy=" + vyMmS + "}";
        }
    }

    /**
     * Control Hub IMU. Hub convention, CCW positive. Its own seq, separate from the board read; match
     * it to board data by tNanos. Valid when the read returned without exception and both values are finite.
     */
    public static final class HubImu {
        public static final HubImu EMPTY = new HubImu(0, 0, false, 0, 0);

        public final long seq;
        public final long tNanos;
        public final boolean valid;
        public final double yawRad;
        public final double yawRateRadS;

        public HubImu(long seq, long tNanos, boolean valid, double yawRad, double yawRateRadS) {
            this.seq = seq;
            this.tNanos = tNanos;
            this.valid = valid;
            this.yawRad = yawRad;
            this.yawRateRadS = yawRateRadS;
        }

        /** A hub read -> sample; valid when both values are finite. Pass NaN for a failed read (spec 005). */
        public static HubImu of(long seq, long tNanos, double yawRad, double yawRateRadS) {
            boolean valid = !Double.isNaN(yawRad) && !Double.isInfinite(yawRad)
                    && !Double.isNaN(yawRateRadS) && !Double.isInfinite(yawRateRadS);
            return new HubImu(seq, tNanos, valid, yawRad, yawRateRadS);
        }

        @Override
        public String toString() {
            return "HubImu{seq=" + seq + " valid=" + valid + " yaw=" + yawRad + " w=" + yawRateRadS + "}";
        }
    }
}
