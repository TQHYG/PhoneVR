/* (C)2026 */
package viritualisres.phonevr;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.util.Log;

/**
 * Listens to Android's TYPE_ROTATION_VECTOR and TYPE_MAGNETIC_FIELD sensors at a low rate (~20 Hz)
 * and extracts the world-frame absolute yaw and pitch of the headset's forward axis (-Z_device) for
 * slow background gyro yaw-drift correction.
 */
public class MagnetometerDriftMonitor implements SensorEventListener {

    private static final String TAG = "PVR-MagDrift";
    // 50 ms (~20 Hz): plenty fast for a 10 s low-pass drift corrector while keeping power very low.
    private static final int SAMPLING_PERIOD_US = 50_000;

    // Shared across activities so SettingsActivity can show the latest compensated yaw angle
    // without loading the native VR library.
    private static volatile float lastCompensatedYawDeg = 0.0f;

    public interface Callback {
        void onMagneticField(float bxUt, float byUt, float bzUt, int accuracy, long timestampNs);

        void onRotationVectorYaw(float magYawRad, float magPitchRad, long timestampNs);
    }

    private final SensorManager sensorManager;
    private final Sensor rotationVectorSensor;
    private final Sensor magneticFieldSensor;
    private final Callback callback;
    private final float[] rotationMatrix = new float[9];

    private boolean registered = false;
    private int magneticAccuracy = SensorManager.SENSOR_STATUS_UNRELIABLE;

    public MagnetometerDriftMonitor(Context context, Callback callback) {
        this.sensorManager = (SensorManager) context.getSystemService(Context.SENSOR_SERVICE);
        this.rotationVectorSensor =
                sensorManager != null
                        ? sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)
                        : null;
        this.magneticFieldSensor =
                sensorManager != null
                        ? sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD)
                        : null;
        this.callback = callback;
    }

    public static void setLastCompensatedYawDeg(float yawDeg) {
        lastCompensatedYawDeg = yawDeg;
    }

    public static float getLastCompensatedYawDeg() {
        return lastCompensatedYawDeg;
    }

    public boolean isAvailable() {
        return sensorManager != null && rotationVectorSensor != null && magneticFieldSensor != null;
    }

    public void start() {
        if (registered || !isAvailable()) {
            return;
        }
        sensorManager.registerListener(this, magneticFieldSensor, SAMPLING_PERIOD_US);
        sensorManager.registerListener(this, rotationVectorSensor, SAMPLING_PERIOD_US);
        registered = true;
        Log.i(TAG, "Magnetometer drift monitor started");
    }

    public void stop() {
        if (!registered || sensorManager == null) {
            return;
        }
        sensorManager.unregisterListener(this);
        registered = false;
        Log.i(TAG, "Magnetometer drift monitor stopped");
    }

    @Override
    public void onSensorChanged(SensorEvent event) {
        if (callback == null || event == null || event.sensor == null) {
            return;
        }
        int type = event.sensor.getType();
        if (type == Sensor.TYPE_MAGNETIC_FIELD) {
            magneticAccuracy = event.accuracy;
            callback.onMagneticField(
                    event.values[0],
                    event.values[1],
                    event.values[2],
                    magneticAccuracy,
                    event.timestamp);
        } else if (type == Sensor.TYPE_ROTATION_VECTOR) {
            SensorManager.getRotationMatrixFromVector(rotationMatrix, event.values);
            // rotationMatrix is 3x3 row-major R_enu_from_device (East, North, Up).
            // The wearer's forward viewing axis is -Z_device = -(3rd column of R), regardless of
            // whether the phone sits in landscape-left or landscape-right inside the headset.
            float fwdEast = -rotationMatrix[2];
            float fwdNorth = -rotationMatrix[5];
            float fwdUp = -rotationMatrix[8];
            float horiz = (float) Math.hypot(fwdEast, fwdNorth);
            // CCW around +Z_up (turning head LEFT increases yaw), matching VR world +Y CCW.
            float magYawRad = (float) Math.atan2(-fwdEast, fwdNorth);
            float magPitchRad = (float) Math.atan2(fwdUp, horiz);
            callback.onRotationVectorYaw(magYawRad, magPitchRad, event.timestamp);
        }
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {
        if (sensor != null && sensor.getType() == Sensor.TYPE_MAGNETIC_FIELD) {
            magneticAccuracy = accuracy;
        }
    }
}
