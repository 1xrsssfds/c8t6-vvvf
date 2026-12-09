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
 * 三个手柄控件共用的绘制原语：dp/sp 换算、Paint、黄铜色滑块与颜色表。
 * 把手在牵引、方向、增益三个视图中的视觉语言保持一致，集中到此类避免逐类重复。
 */
private class LeverArtwork(context: Context) {
    private val density = context.resources.displayMetrics.density
    private val scaledDensity = context.resources.displayMetrics.scaledDensity

    val paint = Paint(Paint.ANTI_ALIAS_FLAG)
    val knob = RectF()
    val band = RectF()

    fun dp(v: Float): Float = v * density
    fun sp(v: Float): Float = v * scaledDensity

    /** 黄铜色圆角矩形滑块：填充、深色描边，牵引手柄另带一条中线。 */
    fun drawKnob(canvas: Canvas, rect: RectF, radius: Float, centerLine: Boolean) {
        paint.style = Paint.Style.FILL
        paint.color = COLOR_KNOB
        canvas.drawRoundRect(rect, radius, radius, paint)
        paint.style = Paint.Style.STROKE
        paint.strokeWidth = dp(1.8f)
        paint.color = COLOR_KNOB_OUTLINE
        canvas.drawRoundRect(rect, radius, radius, paint)
        if (centerLine) {
            paint.strokeWidth = dp(1.2f)
            canvas.drawLine(rect.centerX() - dp(9f), rect.centerY(),
                rect.centerX() + dp(9f), rect.centerY(), paint)
        }
        paint.style = Paint.Style.FILL
    }

    /** 黄铜色圆形旋钮（增益手柄），保持与桌面参考 UI 一致的圆形外观。 */
    fun drawRoundKnob(canvas: Canvas, cx: Float, cy: Float, radius: Float) {
        paint.style = Paint.Style.FILL
        paint.color = COLOR_KNOB
        canvas.drawCircle(cx, cy, radius, paint)
        paint.style = Paint.Style.STROKE
        paint.strokeWidth = dp(1.8f)
        paint.color = COLOR_KNOB_OUTLINE
        canvas.drawCircle(cx, cy, radius, paint)
        paint.style = Paint.Style.FILL
    }

    companion object {
        val COLOR_KNOB = Color.rgb(242, 207, 56)
        val COLOR_KNOB_OUTLINE = Color.rgb(34, 40, 49)
        val COLOR_RAIL = Color.rgb(148, 163, 184)
        val COLOR_TEXT_MUTED = Color.rgb(71, 85, 105)
    }
}

/**
 * 纵向 16 级牵引/制动手柄，与桌面端 cab 控件一致：
 * 顶端为紧急制动（0 级），底端为 P5（15 级），整条滑轨是一个触摸区，
 * 任意一级都可点选。
 */
class TractionLeverView(context: Context, private val onNotch: (Int) -> Unit) : View(context) {

    var selectedNotch = 10
        set(value) {
            field = value.coerceIn(NOTCH_MIN, NOTCH_MAX)
            invalidate()
        }

    private val labels = listOf(
        "紧急制动", "B8", "B7", "B6", "B5", "B4", "B3", "B2",
        "B1", "滑行", "惰行", "P1", "P2", "P3", "P4", "P5"
    )
    private val art = LeverArtwork(context)

    private val padTop get() = art.dp(16f)
    private val padBottom get() = art.dp(16f)
    private val railX get() = art.dp(30f)
    private val span get() = (height - padTop - padBottom).coerceAtLeast(1f)

    private fun yFor(index: Int): Float = padTop + span * index / NOTCH_MAX.toFloat()

    private fun zoneColor(index: Int): Int = when {
        index == 0 -> Color.rgb(178, 34, 34)
        index in 1..8 -> Color.rgb(161, 98, 7)
        index == 9 -> Color.rgb(21, 128, 61)
        index == 10 -> Color.rgb(71, 85, 105)
        else -> Color.rgb(29, 78, 216)
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.WHITE)
        val p = art.paint
        val rail = railX

        // 滑轨与两端圆帽，让行程读起来像一条槽。
        p.style = Paint.Style.STROKE
        p.strokeCap = Paint.Cap.ROUND
        p.strokeWidth = art.dp(5f)
        p.color = LeverArtwork.COLOR_RAIL
        canvas.drawLine(rail, padTop, rail, height - padBottom, p)

        // 当前级整行高亮，即使手指遮住滑轨也能看清选中行。
        val rowH = span / NOTCH_MAX.toFloat()
        val y = yFor(selectedNotch)
        art.band.set(art.dp(6f), y - rowH * 0.42f, width - art.dp(6f), y + rowH * 0.42f)
        p.style = Paint.Style.FILL
        p.color = Color.rgb(226, 238, 252)
        canvas.drawRoundRect(art.band, art.dp(7f), art.dp(7f), p)

        p.strokeCap = Paint.Cap.BUTT
        for (index in labels.indices) {
            val cy = yFor(index)
            val selected = index == selectedNotch
            val color = zoneColor(index)
            p.strokeWidth = if (selected) art.dp(2.4f) else art.dp(1.4f)
            p.color = color
            p.style = Paint.Style.STROKE
            canvas.drawLine(rail - art.dp(7f), cy, rail + art.dp(7f), cy, p)

            p.style = Paint.Style.FILL
            p.typeface = if (selected) Typeface.DEFAULT_BOLD else Typeface.DEFAULT
            p.textSize = art.sp(if (selected) 14.5f else 12.5f)
            p.textAlign = Paint.Align.LEFT
            p.color = if (selected) Color.rgb(17, 24, 39) else color
            canvas.drawText(labels[index], rail + art.dp(26f), cy + p.textSize * 0.36f, p)
            if (selected) {
                p.textAlign = Paint.Align.RIGHT
                p.textSize = art.sp(11f)
                p.color = Color.rgb(29, 78, 216)
                canvas.drawText("$index", width - art.dp(8f), cy + p.textSize * 0.36f, p)
            }
        }

        art.knob.set(rail - art.dp(15f), y - art.dp(10f), rail + art.dp(15f), y + art.dp(10f))
        art.drawKnob(canvas, art.knob, art.dp(6f), centerLine = true)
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
        val notch = (((touchY - padTop) / span) * NOTCH_MAX)
            .roundToInt().coerceIn(NOTCH_MIN, NOTCH_MAX)
        if (notch == selectedNotch) return
        selectedNotch = notch
        performHapticFeedback(HapticFeedbackConstants.CLOCK_TICK)
        onNotch(notch)
    }

    companion object {
        private const val NOTCH_MIN = 0
        private const val NOTCH_MAX = 15
    }
}

/**
 * 两位方向手柄（前进/反转）：上绿前进、下红反转，点选切换。
 * 固件只在 0 Hz 接受方向切换，合法性由调用方校验。
 */
class DirectionLeverView(context: Context, private val onDirection: (Int) -> Unit) : View(context) {

    var direction = 0
        set(value) {
            field = if (value == 0) 0 else 1
            invalidate()
        }

    private val art = LeverArtwork(context)
    private val topY get() = art.dp(26f)
    private val bottomY get() = height - art.dp(26f)

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.WHITE)
        val p = art.paint
        val rail = art.dp(24f)
        val top = topY
        val bottom = bottomY

        p.style = Paint.Style.STROKE
        p.strokeCap = Paint.Cap.ROUND
        p.strokeWidth = art.dp(5f)
        p.color = LeverArtwork.COLOR_RAIL
        canvas.drawLine(rail, top, rail, bottom, p)
        p.strokeCap = Paint.Cap.BUTT

        for (value in 0..1) {
            val y = if (value == 0) top else bottom
            val color = if (value == 0) Color.rgb(23, 107, 58) else Color.rgb(165, 42, 42)
            val selected = value == direction
            p.style = Paint.Style.STROKE
            p.strokeWidth = if (selected) art.dp(3.2f) else art.dp(1.6f)
            p.color = color
            canvas.drawLine(rail - art.dp(9f), y, rail + art.dp(10f), y, p)

            p.style = Paint.Style.FILL
            p.typeface = if (selected) Typeface.DEFAULT_BOLD else Typeface.DEFAULT
            p.textAlign = Paint.Align.LEFT
            p.textSize = art.sp(if (selected) 15f else 13f)
            p.color = color
            canvas.drawText(if (value == 0) "前进" else "反转", rail + art.dp(18f), y - art.dp(2f), p)
            p.textSize = art.sp(10.5f)
            p.color = LeverArtwork.COLOR_TEXT_MUTED
            canvas.drawText(if (value == 0) "U-V-W" else "U-W-V", rail + art.dp(18f), y + art.sp(12f), p)
        }

        val y = if (direction == 0) top else bottom
        art.knob.set(rail - art.dp(17f), y - art.dp(9f), rail + art.dp(17f), y + art.dp(9f))
        art.drawKnob(canvas, art.knob, art.dp(5f), centerLine = false)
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
 * 横向调制比倍率手柄（GAIN），范围 0.00–2.00：蓝色轨道、两端刻度、上方实时值。
 * 拖动时持续通过 [onPreview] 上报，松手后 [onCommit] 交付最终值；
 * 上位机对 UART 写入做合并，避免拖动过程中淹没链路。
 */
class GainLeverView(context: Context, private val onCommit: (Double) -> Unit) : View(context) {

    /** 实时拖动回调（仅数值）；[onCommit] 为松手时的最终值。 */
    var onPreview: ((Double) -> Unit)? = null

    var gain = 1.0
        set(value) {
            field = value.coerceIn(GAIN_MIN, GAIN_MAX)
            invalidate()
        }

    /** 手指按下期间为 true，[MainActivity] 此时跳过旋钮同步。 */
    var isDragging = false
        private set

    private val art = LeverArtwork(context)
    private val padX get() = art.dp(20f)
    private val railY get() = art.dp(28f)
    private val spanX get() = (width - padX * 2).coerceAtLeast(1f)

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.WHITE)
        val p = art.paint

        // 轨道：灰色余量 + 到旋钮为止的蓝色填充。
        p.style = Paint.Style.STROKE
        p.strokeCap = Paint.Cap.ROUND
        p.strokeWidth = art.dp(6f)
        p.color = Color.rgb(226, 232, 240)
        canvas.drawLine(padX, railY, width - padX, railY, p)
        p.color = Color.rgb(37, 99, 235)
        canvas.drawLine(padX, railY, padX + spanX * (gain / GAIN_MAX).toFloat(), railY, p)
        p.strokeCap = Paint.Cap.BUTT

        // 轨道下方 0.0 .. 2.0 刻度。
        p.style = Paint.Style.FILL
        p.textSize = art.sp(10f)
        p.textAlign = Paint.Align.CENTER
        p.typeface = Typeface.DEFAULT
        p.color = Color.rgb(100, 116, 139)
        for (i in 0..4) {
            val x = padX + spanX * i / 4f
            canvas.drawText("%.1f".format(Locale.US, i / 2.0), x, railY + art.dp(17f), p)
        }

        // 与牵引/方向手柄配色一致的黄铜色圆形旋钮。
        val kx = padX + spanX * (gain / GAIN_MAX).toFloat()
        art.drawRoundKnob(canvas, kx, railY, art.dp(12f))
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
        val value = ((fraction * GAIN_MAX * 100.0).roundToInt() / 100.0)
            .coerceIn(GAIN_MIN, GAIN_MAX)
        if (value != gain) {
            gain = value
            performHapticFeedback(HapticFeedbackConstants.CLOCK_TICK)
        }
    }

    companion object {
        private const val GAIN_MIN = 0.0
        private const val GAIN_MAX = 2.0
    }
}
