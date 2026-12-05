package org.structuredlight.projector;

import android.app.Activity;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Rect;
import android.os.Bundle;
import android.view.View;
import android.view.WindowManager;
import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.PrintWriter;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.util.concurrent.FutureTask;
import java.util.concurrent.TimeUnit;

public final class PatternActivity extends Activity {
    private static final int PORT = 8765;
    private static final int PATTERN_COUNT = 47;
    private final Bitmap[] patterns = new Bitmap[PATTERN_COUNT + 1];
    private ServerSocket server;
    private volatile Socket client;
    private PatternView view;
    private boolean active;

    @Override public void onCreate(Bundle state) {
        super.onCreate(state);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        hideSystemBars();
        try {
            BitmapFactory.Options options = new BitmapFactory.Options();
            options.inScaled = false;
            // 条纹沿一个方向不变。只预载一行或一列，绘制时沿另一轴展开。
            options.inPreferredConfig = Bitmap.Config.RGB_565;
            for (int index = 2; index < patterns.length; index++) {
                if (index == 44 || index == 45) continue;
                try (InputStream image = getAssets().open(index + ".png")) {
                    patterns[index] = BitmapFactory.decodeStream(image, null, options);
                }
                if (patterns[index] == null) throw new IOException("Invalid pattern " + index);
            }
            view = new PatternView();
            setContentView(view);
            server = new ServerSocket(PORT, 1, InetAddress.getByName("127.0.0.1"));
            final ServerSocket listener = server;
            new Thread(() -> serve(listener), "pattern-control").start();
        } catch (IOException error) {
            throw new IllegalStateException("Cannot start pattern player", error);
        }
    }

    @Override protected void onResume() {
        super.onResume();
        active = true;
        hideSystemBars();
    }

    @Override protected void onPause() {
        active = false;
        super.onPause();
    }

    @Override public void onWindowFocusChanged(boolean hasFocus) {
        super.onWindowFocusChanged(hasFocus);
        if (hasFocus) hideSystemBars();
    }

    @Override protected void onDestroy() {
        try {
            server.close();
            Socket connection = client;
            if (connection != null) connection.close();
        } catch (IOException ignored) {
            // Activity is closing.
        }
        super.onDestroy();
    }

    private void hideSystemBars() {
        getWindow().getDecorView().setSystemUiVisibility(
            View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_FULLSCREEN |
            View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION |
            View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION | View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY);
    }

    private void serve(ServerSocket listener) {
        while (!listener.isClosed()) {
            try (Socket connection = listener.accept()) {
                client = connection;
                connection.setTcpNoDelay(true);
                BufferedReader input = new BufferedReader(new InputStreamReader(connection.getInputStream(), "US-ASCII"));
                PrintWriter output = new PrintWriter(connection.getOutputStream(), true);
                String command;
                while ((command = input.readLine()) != null) {
                    if ("PING".equals(command)) {
                        output.println("READY " + PATTERN_COUNT);
                    } else {
                        output.println(selectPattern(command));
                    }
                }
            } catch (IOException ignored) {
                // The host can reconnect after closing the socket or unplugging USB.
            } finally {
                client = null;
            }
        }
    }

    private String selectPattern(String command) {
        if (!command.matches("SHOW [0-9]{1,2}")) return "ERR command";
        int index = Integer.parseInt(command.substring(5));
        if (index >= patterns.length) return "ERR pattern";
        FutureTask<String> selection = new FutureTask<>(() -> {
            if (!active || !view.hasWindowFocus()) return "ERR not foreground";
            if (view.getWidth() != 1280 || view.getHeight() != 720) return "ERR display size";
            view.index = index;
            view.invalidate();
            return "OK " + index;
        });
        runOnUiThread(selection);
        try {
            // OK confirms UI selection. Only the camera can verify the emitted light.
            return selection.get(1500, TimeUnit.MILLISECONDS);
        } catch (Exception error) {
            selection.cancel(false);
            return "ERR UI timeout";
        }
    }

    private final class PatternView extends View {
        int index;
        private final Paint pixels = new Paint();
        private final Rect screen = new Rect(0, 0, 1280, 720);

        PatternView() {
            super(PatternActivity.this);
            pixels.setFilterBitmap(false);
        }

        @Override protected void onDraw(Canvas canvas) {
            if (index == 0 || index == 1) {
                canvas.drawColor(index == 0 ? Color.BLACK : Color.WHITE);
            } else if (index == 44 || index == 45) {
                int gray = index == 44 ? 64 : 96;
                canvas.drawColor(Color.rgb(gray, gray, gray));
            } else {
                canvas.drawBitmap(patterns[index], null, screen, pixels);
            }
        }
    }
}
