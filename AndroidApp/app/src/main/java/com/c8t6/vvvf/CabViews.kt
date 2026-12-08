package com.c8t6.vvvf

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.RectF
import android.graphics.Typeface
import android.view.HapticFeedbackConstants
import android.view.MotionEvent
import android.view.View
import java.util.Locale
import kotlin.math.roundToInt

/**
 * Vertical 16-notch traction / brake handle, mirroring the desktop cab widget:
 * notch 0 (emergency brake) sits at the top, P5 at the bottom, the whole strip
 * is one touch target and every notch row can be tapped directly.
 */
class TractionLeverView(context: Context, private val onNotch: (Int) -> Unit) : View(context) {

    var selectedNotch = 10
        set(value) {
            field = value.coerceIn(0, 15)
            invalidate()
        }

    private val labels = listOf(
        "紧急制动", "B8", "B7", "B6", "B5", "B4", "B3", "B2",
        "B1", "滑行", "惰行", "P1", "P2", "P3", "P4", "P5"
    )
    private val p = Paint(Paint.ANTI_ALIAS_FLAG)
    private val band = RectF()
    private val knob = RectF()

    private val padTop get() = dp(16f)
    private val padBottom get() = dp(16f)

    private fun dp(v: Float) = v * resources.displayMetrics.density
    private fun sp(v: Float) = v * resources.displayMetrics.scaledDensity

    private fun zoneColor(index: Int): Int = when {
        index == 0 -> Color.rgb(178, 34, 34)
        index in 1..8 -> Color.rgb(161, 98, 7)
        index == 9 -> Color.rgb(21, 128, 61)
        index == 10 -> Color.rgb(71, 85, 105)
        else -> Color.rgb(29, 78, 216)
    }

    private fun railX() = dp(30f)
    private fun span() = (height - padTop - padBottom).coerceAtLeast(1f)
    private fun yFor(index: Int) = padTop + span() * index / 15f

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.WHITE)
        val rail = railX()

        // Rail plus a soft cap at both ends so the travel range reads as a slot.
        p.style = Paint.Style.STROKE
        p.strokeCap = Paint.Cap.ROUND
        p.strokeWidth = dp(5f)
        p.color = Color.rgb(148, 163, 184)
        canvas.drawLine(rail, padTop, rail, height - padBottom, p)

        // Current notch: full-width highlight so the selected row is obvious
        // even when a finger covers the rail.
        val rowH = span() / 15f
        val y = yFor(selectedNotch)
        band.set(dp(6f), y - rowH * 0.42f, width - dp(6f), y + rowH * 0.42f)
        p.style = Paint.Style.FILL
        p.color = Color.rgb(226, 238, 252)
        canvas.drawRoundRect(band, dp(7f), dp(7f), p)

        p.strokeCap = Paint.Cap.BUTT
        for (index in labels.indices) {
            val cy = yFor(index)
            val selected = index == selectedNotch
            val color = zoneColor(index)
            p.strokeWidth = if (selected) dp(2.4f) else dp(1.4f)
            p.color = color
            p.style = Paint.Style.STROKE
            canvas.drawLine(rail - dp(7f), cy, rail + dp(7f), cy, p)
            p.style = Paint.Style.FILL
            p.typeface = if (selected) Typeface.DEFAULT_BOLD else Typeface.DEFAULT
            p.textSize = sp(if (selected) 14.5f else 12.5f)
            p.textAlign = Paint.Align.LEFT
            p.color = if (selected) Color.rgb(17, 24, 39) else color
            canvas.drawText(labels[index], rail + dp(26f), cy + p.textSize * 0.36f, p)
            if (selected) {
                p.textAlign = Paint.Align.RIGHT
                p.textSize = sp(11f)
                p.color = Color.rgb(29, 78, 216)
                canvas.drawText("$index", width - dp(8f), cy + p.textSize * 0.36f, p)
            }
        }

        // Handle: a yellow bar straddling the rail, like the desktop knob.
        p.style = Paint.Style.FILL
        p.color = Color.rgb(242, 207, 56)
        knob.set(rail - dp(15f), y - dp(10f), rail + dp(15f), y + dp(10f))
        canvas.drawRoundRect(knob, dp(6f), dp(6f), p)
        p.style = Paint.Style.STROKE
        p.strokeWidth = dp(1.8f)
        p.color = Color.rgb(34, 40, 49)
        canvas.drawRoundRect(knob, dp(6f), dp(6f), p)
        p.strokeWidth = dp(1.2f)
        canvas.drawLine(rail - dp(9f), y, rail + dp(9f), y, p)
        p.style = Paint.Style.FILL
    }

    override fun onTouchEvent(event: MotionEvent): Boolean {
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                parent?.requestDisallowInterceptTouchEvent(true)
                pick(event.y)
                return true
            }
            MotionEvent.ACTION_MOVE -> {
                pick(event.y)
                return true
            }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                parent?.requestDisallowInterceptTouchEvent(false)
                return true
            }
        }
        return super.onTouchEvent(event)
    }

    private fun pick(touchY: Float) {
        val fraction = (touchY - padTop) / span()
        val notch = (fraction * 15f).roundToInt().coerceIn(0, 15)
        if (notch == selectedNotch) return
        selectedNotch = notch
        performHapticFeedback(HapticFeedbackConstants.CLOCK_TICK)
        onNotch(notch)
    }
}

/**
 * Two-position direction handle (forward / reverse) drawn as the desktop one:
 * forward on top in green, reverse below in red, tap either position to switch.
 * The firmware only accepts a change at 0 Hz, so the caller validates it.
 */
class DirectionLeverView(context: Context, private val onDirection: (Int) -> Unit) : View(context) {

    var direction = 0
        set(value) {
            field = if (value == 0) 0 else 1
            invalidate()
        }

    private val p = Paint(Paint.ANTI_ALIAS_FLAG)
    private val knob = RectF()

    private fun dp(v: Float) = v * resources.displayMetrics.density
    private fun sp(v: Float) = v * resources.displayMetrics.scaledDensity

    private fun topY() = dp(26f)
    private fun bottomY() = height - dp(26f)

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.WHITE)
        val rail = dp(24f)
        val top = topY()
        val bottom = bottomY()

        p.style = Paint.Style.STROKE
        p.strokeCap = Paint.Cap.ROUND
        p.strokeWidth = dp(5f)
        p.color = Color.rgb(148, 163, 184)
        canvas.drawLine(rail, top, rail, bottom, p)
        p.strokeCap = Paint.Cap.BUTT

        listOf(0, 1).forEach { value ->
            val y = if (value == 0) top else bottom
            val color = if (value == 0) Color.rgb(23, 107, 58) else Color.rgb(165, 42, 42)
            val selected = value == direction
            p.style = Paint.Style.STROKE
            p.strokeWidth = if (selected) dp(3.2f) else dp(1.6f)
            p.color = color
            canvas.drawLine(rail - dp(9f), y, rail + dp(10f), y, p)
            p.style = Paint.Style.FILL
            p.typeface = if (selected) Typeface.DEFAULT_BOLD else Typeface.DEFAULT
            p.textAlign = Paint.Align.LEFT
            p.textSize = sp(if (selected) 15f else 13f)
            p.color = color
            canvas.drawText(if (value == 0) "前进" else "反转", rail + dp(18f), y - dp(2f), p)
            p.textSize = sp(10.5f)
            p.color = Color.rgb(71, 85, 105)
            canvas.drawText(if (value == 0) "U-V-W" else "U-W-V", rail + dp(18f), y + sp(12f), p)
        }

        val y = if (direction == 0) top else bottom
        p.style = Paint.Style.FILL
        p.color = Color.rgb(242, 207, 56)
        knob.set(rail - dp(17f), y - dp(9f), rail + dp(17f), y + dp(9f))
        canvas.drawRoundRect(knob, dp(5f), dp(5f), p)
        p.style = Paint.Style.STROKE
        p.strokeWidth = dp(1.8f)
        p.color = Color.rgb(34, 40, 49)
        canvas.drawRoundRect(knob, dp(5f), dp(5f), p)
        p.style = Paint.Style.FILL
    }

    override fun onTouchEvent(event: MotionEvent): Boolean {
        if (event.actionMasked == MotionEvent.ACTION_DOWN) {
            val target = if (event.y < height / 2f) 0 else 1
            performHapticFeedback(HapticFeedbackConstants.CLOCK_TICK)
            if (target != direction) onDirection(target)
            return true
        }
        return event.actionMasked == MotionEvent.ACTION_UP
    }
}

/**
 * Horizontal modulation-ratio multiplier (GAIN) handle, 0.00-2.00, laid out
 * like the reference mobile UI: a filled blue track with end labels and the
 * live value drawn above. Dragging moves the knob continuously and reports each
 * change immediately; the host debounces/coalesces the UART writes so the link
 * is not flooded mid-drag. [onCommit] still delivers the final value on release.
 */
class GainLeverView(context: Context, private val onCommit: (Double) -> Unit) : View(context) {

    /** Live drag callback (value only); [onCommit] is the final value on release. */
    var onPreview: ((Double) -> Unit)? = null

    var gain = 1.0
        set(value) {
            field = value.coerceIn(0.0, 2.0)
            invalidate()
        }

    /** True while the finger is down; [MainActivity] skips syncing the knob then. */
    var isDragging = false
        private set

    private val p = Paint(Paint.ANTI_ALIAS_FLAG)

    private fun dp(v: Float) = v * resources.displayMetrics.density
    private fun sp(v: Float) = v * resources.displayMetrics.scaledDensity

    private val padX get() = dp(20f)
    private val railY get() = dp(28f)
    private val spanX get() = (width - padX * 2).coerceAtLeast(1f)

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.WHITE)

        // Track: grey remainder + blue filled part up to the knob.
        p.style = Paint.Style.STROKE
        p.strokeCap = Paint.Cap.ROUND
        p.strokeWidth = dp(6f)
        p.color = Color.rgb(226, 232, 240)
        canvas.drawLine(padX, railY, width - padX, railY, p)
        p.color = Color.rgb(37, 99, 235)
        canvas.drawLine(padX, railY, padX + spanX * (gain / 2.0).toFloat(), railY, p)
        p.strokeCap = Paint.Cap.BUTT

        // Scale ticks 0.0 .. 2.0 under the track.
        p.style = Paint.Style.FILL
        p.textSize = sp(10f)
        p.textAlign = Paint.Align.CENTER
        p.typeface = Typeface.DEFAULT
        p.color = Color.rgb(100, 116, 139)
        for (i in 0..4) {
            val x = padX + spanX * i / 4f
            canvas.drawText("%.1f".format(Locale.US, i / 2.0), x, railY + dp(17f), p)
        }

        // Knob: the same yellow handle as the traction / direction levers.
        val kx = padX + spanX * (gain / 2.0).toFloat()
        p.style = Paint.Style.FILL
        p.color = Color.rgb(242, 207, 56)
        canvas.drawCircle(kx, railY, dp(12f), p)
        p.style = Paint.Style.STROKE
        p.strokeWidth = dp(1.8f)
        p.color = Color.rgb(34, 40, 49)
        canvas.drawCircle(kx, railY, dp(12f), p)
        p.style = Paint.Style.FILL
    }

    override fun onTouchEvent(event: MotionEvent): Boolean {
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                parent?.requestDisallowInterceptTouchEvent(true)
                isDragging = true
                pick(event.x)
                onPreview?.invoke(gain)
                return true
            }
            MotionEvent.ACTION_MOVE -> {
                pick(event.x)
                onPreview?.invoke(gain)
                return true
            }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                parent?.requestDisallowInterceptTouchEvent(false)
                isDragging = false
                onCommit(gain)
                return true
            }
        }
        return super.onTouchEvent(event)
    }

    private fun pick(touchX: Float) {
        val fraction = ((touchX - padX) / spanX).coerceIn(0f, 1f)
        val value = (fraction * 2.0 * 100.0).roundToInt() / 100.0
        if (value != gain) {
            gain = value
            performHapticFeedback(HapticFeedbackConstants.CLOCK_TICK)
        }
    }
}
