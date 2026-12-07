package com.amazingfish.prizeclaw3d.ui

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.util.AttributeSet
import android.view.MotionEvent
import android.view.View
import kotlin.math.hypot
import kotlin.math.min

/**
 * Tactile warm-pastel analog joystick controlling gantry X (left/right) and Z (front/back depth).
 */
class JoystickView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    var onMoveListener: ((moveX: Float, moveZ: Float) -> Unit)? = null

    private val baseFillPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.argb(150, 42, 36, 33)
        style = Paint.Style.FILL
    }
    private val baseRingPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.argb(210, 244, 236, 225)
        style = Paint.Style.STROKE
        strokeWidth = 4f
    }
    private val crossPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.argb(75, 244, 236, 225)
        style = Paint.Style.STROKE
        strokeWidth = 2.5f
    }
    private val knobPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.argb(235, 226, 168, 152) // Cozy warm terracotta pastel
        style = Paint.Style.FILL
    }
    private val knobRimPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.argb(240, 250, 244, 236)
        style = Paint.Style.STROKE
        strokeWidth = 3f
    }

    private var knobX = 0f
    private var knobY = 0f

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val cx = width * 0.5f
        val cy = height * 0.5f
        val outerR = min(width, height) * 0.44f
        val knobR = outerR * 0.42f

        canvas.drawCircle(cx, cy, outerR, baseFillPaint)
        canvas.drawCircle(cx, cy, outerR, baseRingPaint)

        // Subtle axis crosshairs (left/right + depth forward/back)
        val tick = outerR * 0.65f
        canvas.drawLine(cx - tick, cy, cx + tick, cy, crossPaint)
        canvas.drawLine(cx, cy - tick, cx, cy + tick, crossPaint)

        val kx = cx + knobX * (outerR - knobR * 0.55f)
        val ky = cy + knobY * (outerR - knobR * 0.55f)
        canvas.drawCircle(kx, ky, knobR, knobPaint)
        canvas.drawCircle(kx, ky, knobR, knobRimPaint)
    }

    @SuppressLint("ClickableViewAccessibility")
    override fun onTouchEvent(event: MotionEvent): Boolean {
        val cx = width * 0.5f
        val cy = height * 0.5f
        val maxR = (min(width, height) * 0.36f).coerceAtLeast(1f)

        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN, MotionEvent.ACTION_MOVE -> {
                parent?.requestDisallowInterceptTouchEvent(true)
                val dx = (event.x - cx) / maxR
                val dy = (event.y - cy) / maxR
                val mag = hypot(dx.toDouble(), dy.toDouble()).toFloat()
                if (mag > 1f) {
                    knobX = dx / mag
                    knobY = dy / mag
                } else {
                    knobX = dx
                    knobY = dy
                }
                // Screen +X -> Gantry +X; Screen UP (dy < 0) -> Deeper into cabinet (-Z)!
                onMoveListener?.invoke(knobX, knobY)
                invalidate()
                return true
            }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                knobX = 0f
                knobY = 0f
                onMoveListener?.invoke(0f, 0f)
                invalidate()
                return true
            }
        }
        return super.onTouchEvent(event)
    }
}
