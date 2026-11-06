package io.github.aitalra.gesturecine

import android.content.Context
import android.graphics.Color
import android.graphics.PixelFormat
import android.provider.Settings
import android.util.TypedValue
import android.view.Gravity
import android.view.WindowManager
import android.widget.TextView

/**
 * Optional small status text over other apps (the "Display over other apps" permission, granted by the user in
 * system settings). It cannot be touched or focused, so it never intercepts input meant for the app below.
 * Note: a screen capture includes overlays, so the badge is also in the captured frames (a small corner area).
 */
class FloatingBadge(private val context: Context) {
    private val wm = context.getSystemService(WindowManager::class.java)
    private var view: TextView? = null

    fun show(): Boolean {
        if (view != null) return true
        if (!Settings.canDrawOverlays(context)) return false
        val tv = TextView(context).apply {
            setTextColor(Color.WHITE)
            setBackgroundColor(Color.argb(160, 0, 0, 0))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 12f)
            setPadding(12, 6, 12, 6)
            text = "gesture-cine: starting"
        }
        val params = WindowManager.LayoutParams(
            WindowManager.LayoutParams.WRAP_CONTENT,
            WindowManager.LayoutParams.WRAP_CONTENT,
            WindowManager.LayoutParams.TYPE_APPLICATION_OVERLAY,
            WindowManager.LayoutParams.FLAG_NOT_FOCUSABLE or WindowManager.LayoutParams.FLAG_NOT_TOUCHABLE or
                WindowManager.LayoutParams.FLAG_LAYOUT_IN_SCREEN,
            PixelFormat.TRANSLUCENT,
        ).apply {
            gravity = Gravity.TOP or Gravity.END
            alpha = 0.8f   // Android 12+ lets touches pass through untrusted overlays only at alpha <= 0.8
        }
        return try {
            wm.addView(tv, params)
            view = tv
            true
        } catch (e: Exception) {
            false
        }
    }

    fun update(text: String) {
        view?.text = text
    }

    fun hide() {
        view?.let {
            try {
                wm.removeView(it)
            } catch (e: Exception) {
                // already removed
            }
        }
        view = null
    }
}
