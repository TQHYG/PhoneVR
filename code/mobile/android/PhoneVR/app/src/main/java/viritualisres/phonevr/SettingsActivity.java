/* (C)2026 */
package viritualisres.phonevr;

import android.content.Context;
import android.content.SharedPreferences;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;
import android.view.View;
import android.widget.AdapterView;
import android.widget.ArrayAdapter;
import android.widget.SeekBar;
import android.widget.Spinner;
import android.widget.TextView;
import androidx.appcompat.app.AppCompatActivity;
import androidx.appcompat.widget.SwitchCompat;
import com.google.ar.core.ArCoreApk;

/**
 * The settings screen shown from the start screen, before VR starts. Every change is saved at once
 * to the "settings" preferences and read by ALVRActivity when VR starts.
 */
public class SettingsActivity extends AppCompatActivity {

    private static final String TAG = "PVR-Settings";

    // The same file ALVRActivity already uses for max_brightness.
    static final String PREFS = "settings";

    static final String KEY_ARCORE_ENABLED = "arcore_enabled";
    static final String KEY_FOV_SCALE = "fov_scale";
    static final String KEY_FLOOR_MODE = "floor_mode";
    static final String KEY_UPSCALING_ENABLED = "upscaling_enabled";
    static final String KEY_PASSTHROUGH_ZOOM = "passthrough_zoom";
    static final String KEY_PASSTHROUGH_SHIFT = "passthrough_shift";
    static final String KEY_LOW_LATENCY_DECODER = "low_latency_decoder";
    static final String KEY_MAG_DRIFT_CORRECTION = "mag_drift_correction";

    static final boolean DEFAULT_ARCORE_ENABLED = true;
    static final float DEFAULT_FOV_SCALE = 0.8f;
    static final int DEFAULT_FLOOR_MODE = 2;
    static final boolean DEFAULT_UPSCALING_ENABLED = true;
    static final float DEFAULT_PASSTHROUGH_ZOOM = 1.0f;
    // Fraction of the eye image's height; positive moves the camera picture down.
    static final float DEFAULT_PASSTHROUGH_SHIFT = 0.0f;
    static final boolean DEFAULT_LOW_LATENCY_DECODER = true;
    static final boolean DEFAULT_MAG_DRIFT_CORRECTION = true;

    // The passthrough size slider covers 50% .. 200% in 1% steps.
    private static final int PASSTHROUGH_MIN_PERCENT = 50;
    private static final int PASSTHROUGH_MAX_PERCENT = 200;
    // The vertical position slider covers -10.0% .. +10.0% of the eye image's height in 0.1%
    // steps (progress 0 .. 200, centre 100).
    private static final int SHIFT_CENTER = 100;

    // The slider covers 60% .. 100% in 1% steps (progress 0 .. 40).
    private static final int FOV_MIN_PERCENT = 60;
    private static final int FOV_MAX_PERCENT = 100;

    // ARCore's availability check can need a moment the first time (it may ask Google Play). While
    // it says "checking", ask again every ARCORE_RECHECK_MS, at most ARCORE_RECHECK_MAX times.
    private static final long ARCORE_RECHECK_MS = 200;
    private static final int ARCORE_RECHECK_MAX = 50; // 10 seconds

    /** Whether ARCore position tracking can be used on this phone. */
    enum ArCoreState {
        /** Supported and Google Play Services for AR is installed. */
        USABLE,
        /** The phone supports ARCore but Google Play Services for AR is missing or too old. */
        NOT_INSTALLED,
        /** The phone does not support ARCore at all. */
        UNSUPPORTED,
        /** ARCore is still working it out; ask again shortly. */
        CHECKING,
        /** The check failed (e.g. no network). Not treated as missing: the switch stays usable. */
        UNKNOWN
    }

    /** Asks ARCore whether it can run here. Quick; safe to call on the main thread. */
    static ArCoreState checkArCore(Context context) {
        ArCoreApk.Availability availability;
        try {
            availability = ArCoreApk.getInstance().checkAvailability(context);
        } catch (Throwable t) {
            Log.w(TAG, "ARCore availability check failed", t);
            return ArCoreState.UNKNOWN;
        }
        Log.i(TAG, "ARCore availability: " + availability);
        switch (availability) {
            case SUPPORTED_INSTALLED:
                return ArCoreState.USABLE;
            case SUPPORTED_NOT_INSTALLED:
            case SUPPORTED_APK_TOO_OLD:
                return ArCoreState.NOT_INSTALLED;
            case UNSUPPORTED_DEVICE_NOT_CAPABLE:
                return ArCoreState.UNSUPPORTED;
            case UNKNOWN_CHECKING:
                return ArCoreState.CHECKING;
            default: // UNKNOWN_ERROR, UNKNOWN_TIMED_OUT
                return ArCoreState.UNKNOWN;
        }
    }

    /** True when ARCore is known to be missing, so it must not be used whatever the setting. */
    static boolean isArCoreKnownMissing(ArCoreState state) {
        return state == ArCoreState.NOT_INSTALLED || state == ArCoreState.UNSUPPORTED;
    }

    private SharedPreferences prefs;
    private TextView fovValue;
    private SwitchCompat arcoreSwitch;
    private TextView arcoreHint;
    private SwitchCompat magDriftSwitch;
    private TextView magStatusText;
    private TextView magCalibratePrompt;
    private SensorManager sensorManager;
    private Sensor magneticSensor;
    private int lastMagAccuracy = SensorManager.SENSOR_STATUS_UNRELIABLE;
    private float lastMagFieldUt = 0.0f;
    private boolean hasMagSample = false;
    private long lastMagUiUpdateMs = 0L;
    private static final long MAG_UI_UPDATE_INTERVAL_MS = 200L;
    private final SensorEventListener magStatusListener =
            new SensorEventListener() {
                @Override
                public void onSensorChanged(SensorEvent event) {
                    if (event == null
                            || event.sensor == null
                            || event.sensor.getType() != Sensor.TYPE_MAGNETIC_FIELD) {
                        return;
                    }
                    float bx = event.values[0];
                    float by = event.values[1];
                    float bz = event.values[2];
                    lastMagFieldUt = (float) Math.sqrt(bx * bx + by * by + bz * bz);
                    lastMagAccuracy = event.accuracy;
                    hasMagSample = true;

                    long now = SystemClock.uptimeMillis();
                    if (now - lastMagUiUpdateMs >= MAG_UI_UPDATE_INTERVAL_MS) {
                        lastMagUiUpdateMs = now;
                        updateMagStatusUi();
                    }
                }

                @Override
                public void onAccuracyChanged(Sensor sensor, int accuracy) {
                    if (sensor != null && sensor.getType() == Sensor.TYPE_MAGNETIC_FIELD) {
                        lastMagAccuracy = accuracy;
                        updateMagStatusUi();
                    }
                }
            };
    private Spinner floorSpinner;
    private SeekBar passthroughSeek;
    private TextView passthroughValue;
    private SeekBar passthroughShiftSeek;
    private TextView passthroughShiftValue;
    // Saves the ARCore switch and greys the floor mode drop-down out when ARCore is off.
    private final android.widget.CompoundButton.OnCheckedChangeListener arcoreListener =
            (button, isChecked) -> {
                prefs.edit().putBoolean(KEY_ARCORE_ENABLED, isChecked).apply();
                updateFloorSpinner();
            };
    private final Handler handler = new Handler(Looper.getMainLooper());
    private int arcoreRechecks = 0;
    private final Runnable arcoreCheck = this::updateArCoreSwitch;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_settings);
        prefs = getSharedPreferences(PREFS, MODE_PRIVATE);

        // ARCore on/off. Whether it can be switched on at all is decided in onResume (see
        // updateArCoreSwitch), so installing ARCore and coming back here unlocks it.
        arcoreSwitch = findViewById(R.id.settings_arcore_switch);
        arcoreHint = findViewById(R.id.settings_arcore_hint);
        arcoreSwitch.setChecked(prefs.getBoolean(KEY_ARCORE_ENABLED, DEFAULT_ARCORE_ENABLED));
        arcoreSwitch.setOnCheckedChangeListener(arcoreListener);

        // Magnetometer yaw drift correction on/off + live sensor status
        magDriftSwitch = findViewById(R.id.settings_mag_drift_switch);
        magStatusText = findViewById(R.id.settings_mag_status);
        magCalibratePrompt = findViewById(R.id.settings_mag_calibrate_prompt);
        sensorManager = (SensorManager) getSystemService(Context.SENSOR_SERVICE);
        magneticSensor =
                sensorManager != null
                        ? sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD)
                        : null;
        boolean hasMagSensors =
                magneticSensor != null
                        && sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR) != null;
        magDriftSwitch.setChecked(
                hasMagSensors
                        && prefs.getBoolean(
                                KEY_MAG_DRIFT_CORRECTION, DEFAULT_MAG_DRIFT_CORRECTION));
        magDriftSwitch.setEnabled(hasMagSensors);
        magDriftSwitch.setOnCheckedChangeListener(
                (button, isChecked) ->
                        prefs.edit().putBoolean(KEY_MAG_DRIFT_CORRECTION, isChecked).apply());
        if (!hasMagSensors) {
            magStatusText.setText(R.string.settings_mag_status_unavailable);
            magCalibratePrompt.setVisibility(View.GONE);
        }

        // Field of view slider
        fovValue = findViewById(R.id.settings_fov_value);
        SeekBar fovSeek = findViewById(R.id.settings_fov_seekbar);
        fovSeek.setMax(FOV_MAX_PERCENT - FOV_MIN_PERCENT);
        int percent = Math.round(prefs.getFloat(KEY_FOV_SCALE, DEFAULT_FOV_SCALE) * 100f);
        percent = Math.max(FOV_MIN_PERCENT, Math.min(FOV_MAX_PERCENT, percent));
        fovSeek.setProgress(percent - FOV_MIN_PERCENT);
        showFovPercent(percent);
        fovSeek.setOnSeekBarChangeListener(
                new SeekBar.OnSeekBarChangeListener() {
                    @Override
                    public void onProgressChanged(SeekBar bar, int progress, boolean fromUser) {
                        int p = FOV_MIN_PERCENT + progress;
                        showFovPercent(p);
                        if (fromUser) {
                            prefs.edit().putFloat(KEY_FOV_SCALE, p / 100f).apply();
                        }
                    }

                    @Override
                    public void onStartTrackingTouch(SeekBar bar) {}

                    @Override
                    public void onStopTrackingTouch(SeekBar bar) {}
                });

        // Passthrough: size of the camera picture
        passthroughValue = findViewById(R.id.settings_passthrough_value);
        passthroughSeek = findViewById(R.id.settings_passthrough_seekbar);
        passthroughSeek.setMax(PASSTHROUGH_MAX_PERCENT - PASSTHROUGH_MIN_PERCENT);
        int ptPercent =
                Math.round(prefs.getFloat(KEY_PASSTHROUGH_ZOOM, DEFAULT_PASSTHROUGH_ZOOM) * 100f);
        ptPercent = Math.max(PASSTHROUGH_MIN_PERCENT, Math.min(PASSTHROUGH_MAX_PERCENT, ptPercent));
        passthroughSeek.setProgress(ptPercent - PASSTHROUGH_MIN_PERCENT);
        passthroughValue.setText(ptPercent + "%");
        passthroughSeek.setOnSeekBarChangeListener(
                new SeekBar.OnSeekBarChangeListener() {
                    @Override
                    public void onProgressChanged(SeekBar bar, int progress, boolean fromUser) {
                        int p = PASSTHROUGH_MIN_PERCENT + progress;
                        passthroughValue.setText(p + "%");
                        if (fromUser) {
                            prefs.edit().putFloat(KEY_PASSTHROUGH_ZOOM, p / 100f).apply();
                        }
                    }

                    @Override
                    public void onStartTrackingTouch(SeekBar bar) {}

                    @Override
                    public void onStopTrackingTouch(SeekBar bar) {}
                });

        // Passthrough: vertical position of the camera picture
        passthroughShiftValue = findViewById(R.id.settings_passthrough_shift_value);
        passthroughShiftSeek = findViewById(R.id.settings_passthrough_shift_seekbar);
        passthroughShiftSeek.setMax(2 * SHIFT_CENTER);
        int shiftProgress =
                SHIFT_CENTER
                        + Math.round(
                                prefs.getFloat(KEY_PASSTHROUGH_SHIFT, DEFAULT_PASSTHROUGH_SHIFT)
                                        * 1000f);
        shiftProgress = Math.max(0, Math.min(2 * SHIFT_CENTER, shiftProgress));
        passthroughShiftSeek.setProgress(shiftProgress);
        showShift(shiftProgress);
        passthroughShiftSeek.setOnSeekBarChangeListener(
                new SeekBar.OnSeekBarChangeListener() {
                    @Override
                    public void onProgressChanged(SeekBar bar, int progress, boolean fromUser) {
                        showShift(progress);
                        if (fromUser) {
                            prefs.edit()
                                    .putFloat(
                                            KEY_PASSTHROUGH_SHIFT,
                                            (progress - SHIFT_CENTER) / 1000f)
                                    .apply();
                        }
                    }

                    @Override
                    public void onStartTrackingTouch(SeekBar bar) {}

                    @Override
                    public void onStopTrackingTouch(SeekBar bar) {}
                });

        // Floor (height) mode
        floorSpinner = findViewById(R.id.settings_floor_spinner);
        ArrayAdapter<CharSequence> adapter =
                ArrayAdapter.createFromResource(
                        this, R.array.floor_mode_choices, android.R.layout.simple_spinner_item);
        adapter.setDropDownViewResource(android.R.layout.simple_spinner_dropdown_item);
        floorSpinner.setAdapter(adapter);
        int mode = prefs.getInt(KEY_FLOOR_MODE, DEFAULT_FLOOR_MODE);
        floorSpinner.setSelection(Math.max(0, Math.min(adapter.getCount() - 1, mode)));
        floorSpinner.setOnItemSelectedListener(
                new AdapterView.OnItemSelectedListener() {
                    @Override
                    public void onItemSelected(
                            AdapterView<?> parent, View view, int position, long id) {
                        prefs.edit().putInt(KEY_FLOOR_MODE, position).apply();
                    }

                    @Override
                    public void onNothingSelected(AdapterView<?> parent) {}
                });

        // Client-side upscaling on/off
        SwitchCompat upscalingSwitch = findViewById(R.id.settings_upscaling_switch);
        upscalingSwitch.setChecked(
                prefs.getBoolean(KEY_UPSCALING_ENABLED, DEFAULT_UPSCALING_ENABLED));
        upscalingSwitch.setOnCheckedChangeListener(
                (button, isChecked) ->
                        prefs.edit().putBoolean(KEY_UPSCALING_ENABLED, isChecked).apply());

        // Low-latency video decoding on/off
        SwitchCompat lowLatencySwitch = findViewById(R.id.settings_low_latency_switch);
        lowLatencySwitch.setChecked(
                prefs.getBoolean(KEY_LOW_LATENCY_DECODER, DEFAULT_LOW_LATENCY_DECODER));
        lowLatencySwitch.setOnCheckedChangeListener(
                (button, isChecked) ->
                        prefs.edit().putBoolean(KEY_LOW_LATENCY_DECODER, isChecked).apply());
    }

    @Override
    protected void onResume() {
        super.onResume();
        arcoreRechecks = 0;
        updateArCoreSwitch();
        if (sensorManager != null && magneticSensor != null) {
            lastMagUiUpdateMs = 0L;
            sensorManager.registerListener(
                    magStatusListener, magneticSensor, SensorManager.SENSOR_DELAY_UI);
            updateMagStatusUi();
        }
    }

    @Override
    protected void onPause() {
        super.onPause();
        handler.removeCallbacks(arcoreCheck);
        if (sensorManager != null) {
            sensorManager.unregisterListener(magStatusListener);
        }
    }

    private void updateMagStatusUi() {
        if (magneticSensor == null) {
            magStatusText.setText(R.string.settings_mag_status_unavailable);
            magCalibratePrompt.setVisibility(View.GONE);
            return;
        }
        if (!hasMagSample) {
            magStatusText.setText(R.string.settings_mag_status_waiting);
            magCalibratePrompt.setVisibility(View.GONE);
            return;
        }
        int accuracyResId;
        switch (lastMagAccuracy) {
            case SensorManager.SENSOR_STATUS_ACCURACY_HIGH:
                accuracyResId = R.string.settings_mag_accuracy_high;
                break;
            case SensorManager.SENSOR_STATUS_ACCURACY_MEDIUM:
                accuracyResId = R.string.settings_mag_accuracy_medium;
                break;
            case SensorManager.SENSOR_STATUS_ACCURACY_LOW:
                accuracyResId = R.string.settings_mag_accuracy_low;
                break;
            default:
                accuracyResId = R.string.settings_mag_accuracy_unreliable;
                break;
        }
        float yawOffsetDeg = MagnetometerDriftMonitor.getLastCompensatedYawDeg();
        magStatusText.setText(
                getString(
                        R.string.settings_mag_status_format,
                        getString(accuracyResId),
                        lastMagFieldUt,
                        yawOffsetDeg));
        boolean needsCalibration = lastMagAccuracy < SensorManager.SENSOR_STATUS_ACCURACY_MEDIUM;
        magCalibratePrompt.setVisibility(needsCalibration ? View.VISIBLE : View.GONE);
    }

    /**
     * Greys out the ARCore switch (shown as off) when ARCore is missing on this phone. The saved
     * setting is left alone, so it comes back as it was if ARCore is installed later.
     */
    private void updateArCoreSwitch() {
        ArCoreState state = checkArCore(this);
        if (state == ArCoreState.CHECKING && arcoreRechecks < ARCORE_RECHECK_MAX) {
            arcoreRechecks++;
            handler.postDelayed(arcoreCheck, ARCORE_RECHECK_MS);
            return;
        }

        boolean missing = isArCoreKnownMissing(state);
        boolean checked = !missing && prefs.getBoolean(KEY_ARCORE_ENABLED, DEFAULT_ARCORE_ENABLED);
        // Change the switch without the listener, so the saved setting is not overwritten.
        arcoreSwitch.setOnCheckedChangeListener(null);
        arcoreSwitch.setChecked(checked);
        arcoreSwitch.setOnCheckedChangeListener(arcoreListener);
        arcoreSwitch.setEnabled(!missing);
        updateFloorSpinner();

        if (state == ArCoreState.UNSUPPORTED) {
            arcoreHint.setText(R.string.settings_arcore_unsupported);
        } else if (state == ArCoreState.NOT_INSTALLED) {
            arcoreHint.setText(R.string.settings_arcore_not_installed);
        } else {
            arcoreHint.setText(R.string.settings_arcore_hint);
        }
    }

    /**
     * The floor (height) mode only matters when ARCore is in use, so the drop-down is greyed out
     * when ARCore is missing on this phone or switched off. Its saved choice is kept either way.
     */
    private void updateFloorSpinner() {
        boolean arcoreInUse = arcoreSwitch.isEnabled() && arcoreSwitch.isChecked();
        floorSpinner.setEnabled(arcoreInUse);
        // Passthrough takes its camera image from ARCore, so it needs ARCore too.
        passthroughSeek.setEnabled(arcoreInUse);
        passthroughShiftSeek.setEnabled(arcoreInUse);
    }

    private void showShift(int progress) {
        int tenths = progress - SHIFT_CENTER; // 0.1% units, positive = lower
        if (tenths == 0) {
            passthroughShiftValue.setText(R.string.settings_passthrough_shift_centered);
        } else if (tenths > 0) {
            passthroughShiftValue.setText(
                    getString(R.string.settings_passthrough_shift_down, tenths / 10f));
        } else {
            passthroughShiftValue.setText(
                    getString(R.string.settings_passthrough_shift_up, -tenths / 10f));
        }
    }

    private void showFovPercent(int percent) {
        fovValue.setText(percent + "%");
    }
}
