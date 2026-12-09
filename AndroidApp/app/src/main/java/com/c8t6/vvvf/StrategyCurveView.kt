package com.c8t6.vvvf

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.view.View
import kotlin.math.ceil
import kotlin.math.max

/** The two quantities are drawn in separate views so each keeps its own y-axis. */
enum class StrategySeries { RATIO, CARRIER }

/** Native preview of the frequency strategy table over its configured range. */
class StrategyCurveView(context: Context) : View(context) {

    var segments: List<StrategySegment> = emptyList()
        set(value) { field = value; invalidate() }
    var banks: List<ChmBank> = emptyList()
        set(value) { field = value; invalidate() }
    var title: String = "策略曲线"
        set(value) { field = value; invalidate() }
    var series: StrategySeries = StrategySeries.RATIO
        set(value) { field = value; invalidate() }

    private val paint = Paint(Paint.ANTI_ALIAS_FLAG)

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
            paint.color = Color.DKGRAY
            paint.textSize = 13f
            paint.textAlign = Paint.Align.CENTER
            canvas.drawText("无策略数据", width / 2f, height / 2f, paint)
            return
        }

        val maxFrequency = max(1.0, list.maxOfOrNull { it.frequencyEndHz } ?: 1.0)
        val isRatio = series == StrategySeries.RATIO
        val sampledMax = list.maxOfOrNull { segment ->
            (0..40).maxOf { index ->
                val f = segment.frequencyStartHz +
                    (segment.frequencyEndHz - segment.frequencyStartHz) * index / 40.0
                if (isRatio) segment.ratioAt(f) else segment.carrierAt(f, banks)
            }
        } ?: 1.0
        val valueMax = if (isRatio) {
            max(1.0, ceil(sampledMax * 4.0) / 4.0)
        } else {
            max(1.0, ceil(sampledMax * 2.0) / 2.0)
        }

        drawGrid(canvas, left, right, top, bottom, maxFrequency, valueMax, isRatio)
        drawCaptions(canvas, left, right, top, bottom, isRatio)
        drawSegmentBoundaries(canvas, list, left, right, top, bottom, maxFrequency)
        drawCurve(canvas, list, left, right, top, bottom, maxFrequency, valueMax, isRatio, banks)
    }

    private fun drawGrid(
        canvas: Canvas, left: Float, right: Float, top: Float, bottom: Float,
        maxFrequency: Double, valueMax: Double, isRatio: Boolean
    ) {
        for (index in 0..5) {
            val y = bottom - (bottom - top) * index / 5f
            paint.color = Color.rgb(230, 234, 238)
            paint.strokeWidth = 1f
            paint.style = Paint.Style.STROKE
            canvas.drawLine(left, y, right, y, paint)
            paint.style = Paint.Style.FILL
            paint.color = Color.DKGRAY
            paint.textSize = 10f
            paint.textAlign = Paint.Align.RIGHT
            val label = if (isRatio) "%.2f".format(valueMax * index / 5.0)
            else "%.0f".format(valueMax * index / 5.0)
            canvas.drawText(label, left - 5f, y + 3f, paint)
        }
        for (index in 0..10) {
            val x = left + (right - left) * index / 10f
            paint.color = Color.rgb(238, 240, 242)
            paint.strokeWidth = 1f
            paint.style = Paint.Style.STROKE
            canvas.drawLine(x, top, x, bottom, paint)
            paint.style = Paint.Style.FILL
            paint.color = Color.DKGRAY
            paint.textAlign = Paint.Align.CENTER
            paint.textSize = 9f
            canvas.drawText("%.0f".format(maxFrequency * index / 10.0), x, bottom + 14f, paint)
        }
    }

    private fun drawCaptions(
        canvas: Canvas, left: Float, right: Float, top: Float, bottom: Float, isRatio: Boolean
    ) {
        paint.color = Color.DKGRAY
        paint.textSize = 11f
        paint.textAlign = Paint.Align.CENTER
        val caption = if (isRatio) "$title — 调制比 m / 基波频率 Hz"
        else "$title — 载波频率 Hz / 基波频率 Hz"
        canvas.drawText(caption, (left + right) / 2f, 16f, paint)
        canvas.drawText(if (isRatio) "m" else "Hz", 22f, (top + bottom) / 2f, paint)
        canvas.drawText("Hz", (left + right) / 2f, height - 5f, paint)
    }

    private fun drawSegmentBoundaries(
        canvas: Canvas,
        list: List<StrategySegment>,
        left: Float, right: Float, top: Float, bottom: Float, maxFrequency: Double
    ) {
        list.forEach { segment ->
            val x = left + (right - left) * (segment.frequencyEndHz / maxFrequency).toFloat()
            paint.style = Paint.Style.STROKE
            paint.strokeWidth = 1.6f
            paint.color = when (segment.mode) {
                "ASYNC" -> Color.rgb(23, 105, 170)
                "SYNC" -> Color.rgb(22, 131, 91)
                "CHM" -> Color.rgb(176, 107, 0)
                "SQUARE" -> Color.rgb(123, 75, 183)
                "DTC" -> Color.rgb(180, 35, 24)
                else -> Color.rgb(55, 65, 81)
            }
            canvas.drawLine(x, top, x, bottom, paint)
        }
    }

    private fun drawCurve(
        canvas: Canvas,
        list: List<StrategySegment>,
        left: Float, right: Float, top: Float, bottom: Float,
        maxFrequency: Double, valueMax: Double, isRatio: Boolean, banks: List<ChmBank>
    ) {
        val path = Path()
        var started = false
        list.forEach { segment ->
            for (index in 0..24) {
                val f = segment.frequencyStartHz +
                    (segment.frequencyEndHz - segment.frequencyStartHz) * index / 24.0
                val value = (if (isRatio) segment.ratioAt(f) else segment.carrierAt(f, banks))
                    .coerceAtLeast(0.0)
                val x = left + (right - left) * (f / maxFrequency).toFloat()
                val y = bottom - (bottom - top) * (value / valueMax).toFloat()
                if (!started) {
                    path.moveTo(x, y)
                    started = true
                } else path.lineTo(x, y)
            }
        }
        paint.color = if (isRatio) Color.rgb(13, 120, 149) else Color.rgb(190, 55, 45)
        paint.strokeWidth = 2.5f
        paint.style = Paint.Style.STROKE
        canvas.drawPath(path, paint)
        paint.style = Paint.Style.FILL
    }
}
