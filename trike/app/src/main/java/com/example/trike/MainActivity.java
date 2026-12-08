package com.example.trike;

import android.app.Activity;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.Build;
import android.os.VibrationEffect;
import android.os.Vibrator;
import android.os.Bundle;
import android.graphics.Rect;
import android.view.View;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;
import android.view.WindowManager;
import android.webkit.JavascriptInterface;
import android.webkit.WebSettings;
import android.webkit.WebView;

public class MainActivity extends Activity implements SensorEventListener {
    private WebView web;
    private SensorManager sm;
    private volatile float[] RG = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    private volatile float[] RM = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    private volatile boolean gotG = false, gotM = false;
    private String sensorName = "none";
    private BufferedWriter logW;
    private long logBytes = 0;

    class Bridge {
        private String str(float[] r) {
            StringBuilder b = new StringBuilder();
            for (int i = 0; i < 9; i++) { if (i > 0) b.append(','); b.append(r[i]); }
            return b.toString();
        }
        @JavascriptInterface public String getG() { return str(RG); }   // gyro+accel (no yaw reference)
        @JavascriptInterface public String getM() { return str(RM); }   // gyro+accel+magnetometer
        @JavascriptInterface public boolean ready() { return gotG; }
        @JavascriptInterface public void log(String l) {
            try { if (logW != null && logBytes < 30000000L) { logW.write(l); logW.newLine(); logBytes += l.length() + 1; } } catch (Exception e) { }
        }
        @JavascriptInterface public boolean readyM() { return gotM; }
        @JavascriptInterface public int getRot() { return getWindowManager().getDefaultDisplay().getRotation(); }
        @JavascriptInterface public void vib(float lv) {   // 0..1 haptic level, called ~15 Hz from the sim
            try {
                Vibrator v = (Vibrator) getSystemService(VIBRATOR_SERVICE);
                if (v == null || !v.hasVibrator()) return;
                if (lv < 0.04f) { v.cancel(); return; }
                if (lv > 1f) lv = 1f;
                if (Build.VERSION.SDK_INT >= 26) {
                    if (Build.VERSION.SDK_INT >= 26 && v.hasAmplitudeControl()) v.vibrate(VibrationEffect.createOneShot(90, Math.max(1, (int) (lv * 255))));
                    else { int on = (int) (20 + 60 * lv), off = (int) (80 - 55 * lv); v.vibrate(VibrationEffect.createWaveform(new long[]{0, on, off}, -1)); }
                } else v.vibrate((long) (30 + 60 * lv));
            } catch (Throwable t) { }
        }
        @JavascriptInterface public String info() { return sensorName; }
    }

    @Override protected void onCreate(Bundle s) {
        super.onCreate(s);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        if (Build.VERSION.SDK_INT >= 28)
            getWindow().getAttributes().layoutInDisplayCutoutMode = WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES;
        sm = (SensorManager) getSystemService(SENSOR_SERVICE);
        web = new WebView(this);
        web.setBackgroundColor(0xff000000);
        WebSettings ws = web.getSettings();
        ws.setJavaScriptEnabled(true);
        ws.setAllowFileAccess(true);
        ws.setMediaPlaybackRequiresUserGesture(false);
        web.addJavascriptInterface(new Bridge(), "Android");
        setContentView(web);
        try {
            File d = getExternalFilesDir(null);
            File f = new File(d, "flight.csv");
            if (f.exists()) f.renameTo(new File(d, "flight_prev.csv"));
            logW = new BufferedWriter(new FileWriter(f), 1 << 16);
        } catch (Exception e) { logW = null; }
        web.loadUrl("file:///android_asset/index.html");
    }

    private void register() {
        sm.unregisterListener(this);
        Sensor g = sm.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR);
        Sensor m = sm.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR);
        if (g == null) g = m;
        sensorName = (g == null ? "NO SENSOR" : "game:" + g.getName()) + (m == null ? "" : " mag:" + m.getName());
        if (g != null) sm.registerListener(this, g, 8000);
        if (m != null && m != g) sm.registerListener(this, m, 8000);
    }

    @Override public void onSensorChanged(SensorEvent e) {
        float[] m = new float[9];
        SensorManager.getRotationMatrixFromVector(m, new float[]{e.values[0], e.values[1], e.values[2]});
        if (e.sensor.getType() == Sensor.TYPE_GAME_ROTATION_VECTOR) { RG = m; gotG = true; if (!gotM) RM = m; }
        else { RM = m; gotM = true; if (!gotG) { RG = m; gotG = true; } }
    }
    @Override public void onAccuracyChanged(Sensor s, int a) {}

    @Override protected void onResume() {
        super.onResume();
        register();
        web.onResume();
        getWindow().getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_FULLSCREEN | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION
            | View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY | View.SYSTEM_UI_FLAG_LAYOUT_STABLE
            | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
    }
    @Override protected void onPause() { super.onPause(); sm.unregisterListener(this); web.onPause(); try { if (logW != null) logW.flush(); } catch (Exception e) { } }

    // keep the system back / nav gestures away from the throttle (left) and flaps (right) edge sliders
    @Override public void onWindowFocusChanged(boolean f) {
        super.onWindowFocusChanged(f);
        if (Build.VERSION.SDK_INT >= 29) {
            final View v = getWindow().getDecorView();
            v.post(new Runnable() { public void run() {
                int w = v.getWidth(), h = v.getHeight(), ew = (int) (90 * getResources().getDisplayMetrics().density), eh = Math.min(h, (int) (200 * getResources().getDisplayMetrics().density));
                List<Rect> r = new ArrayList<Rect>();
                r.add(new Rect(0, (h - eh) / 2, ew, (h + eh) / 2));
                r.add(new Rect(w - ew, h - eh, w, h));
                v.setSystemGestureExclusionRects(r);
            } });
        }
    }
}
