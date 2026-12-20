package org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;

import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;

/**
 * The Limelight's own video (MJPEG at http://172.29.0.1:5800, the Limelight's address on the Control Hub's USB
 * network) as an FTC Dashboard camera stream: FtcDashboard.getInstance().startCameraStream(new LimelightStreamSource(), 0).
 * The laptop can't reach the Limelight directly, the Control Hub can. Shows what the Limelight sees, with its own
 * tag boxes drawn on. A background thread keeps only the newest frame; close() stops it.
 */
public class LimelightStreamSource implements CameraStreamSource {
    public static final String TAG = "Vision_LimelightStream";
    public static final String STREAM_URL = "http://172.29.0.1:5800/";

    private volatile Bitmap latest = null;
    private volatile boolean running = true;
    private final Thread reader;

    public LimelightStreamSource() {
        reader = new Thread(this::readLoop, "LimelightStream");
        reader.setDaemon(true);
        reader.start();
    }

    @Override
    public void getFrameBitmap(Continuation<? extends Consumer<Bitmap>> continuation) {
        Bitmap frame = latest;
        continuation.dispatch(consumer -> consumer.accept(frame));
    }

    /** Newest decoded frame, null until the first one arrives. */
    public Bitmap getLatestFrame() {
        return latest;
    }

    public void close() {
        running = false;
        reader.interrupt();
    }

    private void readLoop() {
        while (running) {
            HttpURLConnection connection = null;
            try {
                connection = (HttpURLConnection) new URL(STREAM_URL).openConnection();
                connection.setConnectTimeout(2000);
                connection.setReadTimeout(2000);
                KLog.d(TAG, "event=connected url=" + STREAM_URL);
                readFrames(new BufferedInputStream(connection.getInputStream(), 64 * 1024));
            } catch (Exception e) {
                KLog.d(TAG, () -> "event=error " + e);
                try {
                    Thread.sleep(500); // Limelight still booting: try again
                } catch (InterruptedException ie) {
                    return;
                }
            } finally {
                if (connection != null) connection.disconnect();
            }
        }
    }

    /** Pull JPEGs out of the multipart stream by their start (FF D8) and end (FF D9) markers. */
    private void readFrames(InputStream in) throws Exception {
        ByteArrayOutputStream jpeg = new ByteArrayOutputStream(64 * 1024);
        boolean inJpeg = false;
        int prev = -1;
        int b;
        while (running && (b = in.read()) != -1) {
            if (!inJpeg) {
                if (prev == 0xFF && b == 0xD8) {
                    inJpeg = true;
                    jpeg.reset();
                    jpeg.write(0xFF);
                    jpeg.write(0xD8);
                }
            } else {
                jpeg.write(b);
                if (prev == 0xFF && b == 0xD9) {
                    inJpeg = false;
                    byte[] bytes = jpeg.toByteArray();
                    Bitmap frame = BitmapFactory.decodeByteArray(bytes, 0, bytes.length);
                    if (frame != null) latest = frame;
                }
            }
            prev = b;
        }
    }
}
