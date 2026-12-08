package com.c8t6.vvvf

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.view.View
import kotlin.math.ceil
import kotlin.math.max

/** Which quantity a strategy chart shows; the two curves are deliberately
 *  rendered as separate views so each gets its own y-axis scale. */
enum class StrategySeries { RATIO, CARRIER }

/**
 * Native strategy preview over the configured fundamental-frequency range.
 * [StrategySeries.RATIO] draws the modulation ratio m; [StrategySeries.CARRIER]
 * draws the carrier frequency program. Segment boundaries are kept in both.
 */
class StrategyCurveView(context: Context) : View(context) {
    var segments: List<StrategySegment> = emptyList()
        set(value) { field = value; invalidate() }
    var banks: List<ChmBank> = emptyList()
        set(value) { field = value; invalidate() }
    var title: String = "策略曲线"
        set(value) { field = value; invalidate() }
    var series: StrategySeries = StrategySeries.RATIO
        set(value) { field = value; invalidate() }

    private val p = Paint(Paint.ANTI_ALIAS_FLAG)

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.WHITE)
        val left = 58f
        val right = width - 18f
        val top = 30f
        val bottom = height - 34f
        if (right <= left || bottom <= top) return
        val list = segments
        if (list.isEmpty()) {
            p.color = Color.DKGRAY; p.textSize = 13f; p.textAlign = Paint.Align.CENTER
            canvas.drawText("无策略数据", width / 2f, height / 2f, p)
            return
        }
        val maxF = max(1.0, list.maxOfOrNull { it.frequencyEndHz } ?: 1.0)
        val isRatio = series == StrategySeries.RATIO

        // Sample the drawn quantity to get a tidy axis maximum.
        val sampledMax = list.maxOfOrNull { segment ->
            (0..40).maxOf { i ->
                val f = segment.frequencyStartHz +
                    (segment.frequencyEndHz - segment.frequencyStartHz) * i / 40.0
                if (isRatio) segment.ratioAt(f) else segment.carrierAt(f, banks)
            }
        } ?: 1.0
        val valueMax = if (isRatio) max(1.0, ceil(sampledMax * 4.0) / 4.0)
        else max(1.0, ceil(sampledMax * 2.0) / 2.0)

        // Horizontal grid + y labels.
        for (i in 0..5) {
            val y = bottom - (bottom - top) * i / 5f
            p.color = Color.rgb(230, 234, 238); p.strokeWidth = 1f
            p.style = Paint.Style.STROKE
            canvas.drawLine(left, y, right, y, p)
            p.style = Paint.Style.FILL
            p.color = Color.DKGRAY; p.textSize = 10f; p.textAlign = Paint.Align.RIGHT
            val label = if (isRatio) "%.2f".format(valueMax * i / 5.0) else "%.0f".format(valueMax * i / 5.0)
            canvas.drawText(label, left - 5f, y + 3f, p)
        }
        // Vertical grid + x labels.
        for (i in 0..10) {
            val x = left + (right - left) * i / 10f
            p.color = Color.rgb(238, 240, 242); p.strokeWidth = 1f
            p.style = Paint.Style.STROKE
            canvas.drawLine(x, top, x, bottom, p)
            p.style = Paint.Style.FILL
            p.color = Color.DKGRAY; p.textAlign = Paint.Align.CENTER; p.textSize = 9f
            canvas.drawText("%.0f".format(maxF * i / 10.0), x, bottom + 14f, p)
        }
        // Captions.
        p.color = Color.DKGRAY; p.textSize = 11f; p.textAlign = Paint.Align.CENTER
        val caption = if (isRatio) "$title — 调制比 m / 基波频率 Hz" else "$title — 载波频率 Hz / 基波频率 Hz"
        canvas.drawText(caption, (left + right) / 2f, 16f, p)
        canvas.drawText(if (isRatio) "m" else "Hz", 22f, (top + bottom) / 2f, p)
        canvas.drawText("Hz", (left + right) / 2f, height - 5f, p)

        // Segment boundary lines, tinted by modulation mode.
        list.forEach { s ->
            val boundaryX = left + (right - left) * (s.frequencyEndHz / maxF).toFloat()
            p.style = Paint.Style.STROKE
            p.strokeWidth = 1.6f
            p.color = when (s.mode) {
                "ASYNC" -> Color.rgb(23, 105, 170)
                "SYNC" -> Color.rgb(22, 131, 91)
                "CHM" -> Color.rgb(176, 107, 0)
                "SQUARE" -> Color.rgb(123, 75, 183)
                "DTC" -> Color.rgb(180, 35, 24)
                else -> Color.rgb(55, 65, 81)
            }
            canvas.drawLine(boundaryX, top, boundaryX, bottom, p)
        }

        // The curve itself.
        val path = Path()
        var started = false
        list.forEach { s ->
            for (i in 0..24) {
                val f = s.frequencyStartHz + (s.frequencyEndHz - s.frequencyStartHz) * i / 24.0
                val v = (if (isRatio) s.ratioAt(f) else s.carrierAt(f, banks)).coerceAtLeast(0.0)
                val x = left + (right - left) * (f / maxF).toFloat()
                val y = bottom - (bottom - top) * (v / valueMax).toFloat()
                if (!started) { path.moveTo(x, y); started = true } else path.lineTo(x, y)
            }
        }
        p.color = if (isRatio) Color.rgb(13, 120, 149) else Color.rgb(190, 55, 45)
        p.strokeWidth = 2.5f
        p.style = Paint.Style.STROKE
        canvas.drawPath(path, p)
        p.style = Paint.Style.FILL
    }
}
