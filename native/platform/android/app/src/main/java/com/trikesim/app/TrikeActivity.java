package com.trikesim.app;

import android.app.NativeActivity;
import android.graphics.Rect;
import android.hardware.display.DisplayManager;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.VibrationEffect;
import android.os.Vibrator;
import android.view.Display;
import android.view.DisplayCutout;
import android.view.View;
import android.view.WindowInsets;
import android.view.WindowInsetsController;
import android.view.WindowManager;

import java.util.ArrayList;
import java.util.List;

/** Window set-up and the few services that have no NDK interface. The game itself is in libtrike.so. */
public final class TrikeActivity extends NativeActivity implements DisplayManager.DisplayListener {
    static {
        System.loadLibrary("trike");
    }

    private static native void nativeSetDisplay(
            int rotation, float refreshHz, float dpi, int left, int top, int right, int bottom);

    private HandlerThread hapticThread;
    private Handler haptics;
    private Vibrator vibrator;
    private int[] insets = new int[4];

    @Override
    protected void onCreate(Bundle state) {
        hapticThread = new HandlerThread("trike-haptics");
        hapticThread.start();
        haptics = new Handler(hapticThread.getLooper());
        vibrator = getSystemService(Vibrator.class);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        WindowManager.LayoutParams lp = getWindow().getAttributes();
        lp.layoutInDisplayCutoutMode = WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES;
        getWindow().setAttributes(lp);
        super.onCreate(state);
        // Android shows its last screenshot of the app while it starts again: an old view for a second or more.
        if (Build.VERSION.SDK_INT >= 33) setRecentsScreenshotEnabled(false);
        getSystemService(DisplayManager.class).registerDisplayListener(this, new Handler(getMainLooper()));
        View decor = getWindow().getDecorView();
        decor.setOnApplyWindowInsetsListener((v, in) -> {
            DisplayCutout c = in.getDisplayCutout();
            insets = c == null
                    ? new int[4]
                    : new int[] {c.getSafeInsetLeft(), c.getSafeInsetTop(), c.getSafeInsetRight(), c.getSafeInsetBottom()};
            publishDisplay();
            return v.onApplyWindowInsets(in);
        });
        publishDisplay();
    }

    @Override
    protected void onDestroy() {
        getSystemService(DisplayManager.class).unregisterDisplayListener(this);
        super.onDestroy();
        hapticThread.quitSafely();
    }

    @Override
    public void onWindowFocusChanged(boolean focus) {
        super.onWindowFocusChanged(focus);
        if (focus) hideBars();
    }

    @SuppressWarnings("deprecation")
    private void hideBars() {
        if (Build.VERSION.SDK_INT >= 30) {
            getWindow().setDecorFitsSystemWindows(false);
            WindowInsetsController c = getWindow().getInsetsController();
            if (c != null) {
                c.setSystemBarsBehavior(WindowInsetsController.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE);
                c.hide(WindowInsets.Type.systemBars());
            }
        } else {
            getWindow().getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY
                    | View.SYSTEM_UI_FLAG_FULLSCREEN | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION
                    | View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN
                    | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        }
    }

    @SuppressWarnings("deprecation")
    private void publishDisplay() {
        Display d = getWindowManager().getDefaultDisplay();
        nativeSetDisplay(d.getRotation(), d.getRefreshRate(), getResources().getDisplayMetrics().densityDpi,
                insets[0], insets[1], insets[2], insets[3]);
    }

    @Override
    public void onDisplayAdded(int id) {}

    @Override
    public void onDisplayRemoved(int id) {}

    @Override
    public void onDisplayChanged(int id) {
        publishDisplay();
    }

    /** Called from the game thread: amplitude 1..255 for ms milliseconds, 0 cancels. */
    @SuppressWarnings("unused")
    public void vibrate(int amplitude, int ms) {
        haptics.post(() -> {
            if (vibrator == null || !vibrator.hasVibrator()) return;
            if (amplitude <= 0) {
                vibrator.cancel();
            } else {
                vibrator.vibrate(VibrationEffect.createOneShot(Math.max(1, ms), Math.min(255, amplitude)));
            }
        });
    }

    /** Called from the game thread: l, t, r, b quadruples in window pixels. */
    @SuppressWarnings("unused")
    public void setGestureExclusion(int[] v) {
        List<Rect> r = new ArrayList<>();
        for (int i = 0; i + 3 < v.length; i += 4) r.add(new Rect(v[i], v[i + 1], v[i + 2], v[i + 3]));
        runOnUiThread(() -> getWindow().getDecorView().setSystemGestureExclusionRects(r));
    }
}
