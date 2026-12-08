package com.c8t6.vvvf

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.view.View
import java.util.Locale
import kotlin.math.max
import kotlin.math.min

/**
 * Mirror of the firmware's DTC loop-width shaping:
 *   W(f) = Y1 + (Y2 - Y1) * ((f - fs)/(fe - fs))^exp, [fs,fe] = active segment
 *   G(m) = Y1m + (Y2m - Y1m) * ((m - X1)/(X2 - X1))^A, clamped to [0,1]
 *   final width = W * G (only when MPow is enabled)
 *
 * The upper panel shows W(f) in microseconds. The lower panel shows G(m),
 * so the operator can see where the width is boosted/attenuated before it is
 * committed. All samples use the same helpers as the protocol encoder.
 */
class DtcCurveView(context: Context) : View(context) {
    var baseWidthUs: Double = DTC_LOOP_WIDTH_DEFAULT_US
    var curveEnabled: Boolean = false
    var curveY1: Double = 1.1
    var curveY2: Double = 1.1
    var curveExp: Double = 1.0
    var curveStartHz: Double = 0.0
    var curveEndHz: Double = DTC_MAX_FUNDAMENTAL_HZ
    var mpowEnabled: Boolean = false
    var mpowX1: Double = 0.0
    var mpowX2: Double = DTC_MPOW_X2_DEFAULT
    var mpowA: Double = 1.0
    var mpowY1: Double = 1.0
    var mpowY2: Double = 1.0

    private val paint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val grid = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = 0xFFE2E8F0.toInt(); strokeWidth = 1f
    }
    private val axis = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = 0xFF475569.toInt(); textSize = 22f
    }
    private val curvePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = 0xFF0E7490.toInt(); strokeWidth = 4f; style = Paint.Style.STROKE
    }
    private val flatPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = 0xFF94A3B8.toInt(); strokeWidth = 3f; style = Paint.Style.STROKE
    }

    private fun widthAt(f: Double): Double =
        if (curveEnabled) dtcFrequencyLoopWidthUs(
            f, curveStartHz, curveEndHz, curveY1, curveY2, curveExp)
        else baseWidthUs

    private fun gainAt(m: Double): Double =
        if (mpowEnabled) dtcRatioGain(m, mpowX1, mpowX2, mpowA, mpowY1, mpowY2)
        else 1.0

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.WHITE)
        val w = width.toFloat()
        val h = height.toFloat()
        if (w < 160f || h < 160f) return
        val half = h / 2f
        drawPanel(canvas, 8f, 8f, w - 16f, half - 12f,
            "环宽 W(f)  μs   ${curveStartHz.toInt()}～${curveEndHz.toInt()} Hz（当前段）",
            (0..120).map { i ->
                val f = curveStartHz + (curveEndHz - curveStartHz) * i / 120.0
                f to widthAt(f)
            }, "μs")
        drawPanel(canvas, 8f, half + 8f, w - 16f, h - half - 16f,
            "调制比增益 G(m)   m 0～2（X1=${mpowX1}, X2=${mpowX2}）",
            (0..120).map { i ->
                val m = 2.0 * i / 120.0
                m to gainAt(m)
            }, "×")
    }

    private fun drawPanel(
        canvas: Canvas, x0: Float, y0: Float, x1: Float, y1: Float,
        title: String, samples: List<Pair<Double, Double>>, unit: String
    ) {
        val left = x0 + 58f
        val right = x1 - 12f
        val top = y0 + 38f
        val bottom = y1 - 26f
        if (right <= left || bottom <= top) return

        val values = samples.map { it.second }
        var vMin = min(0.0, values.minOrNull() ?: 0.0)
        var vMax = max(1.0, values.maxOrNull() ?: 1.0)
        if (vMax - vMin < 1e-6) vMax = vMin + 1.0
        val pad = (vMax - vMin) * 0.12
        vMin -= pad; vMax += pad

        val xSpan = (right - left).toDouble()
        val ySpan = (bottom - top).toDouble()
        fun px(x: Double) = (left + xSpan * x).toFloat()
        fun py(v: Double) = (bottom - ySpan * (v - vMin) / (vMax - vMin)).toFloat()

        axis.textAlign = Paint.Align.LEFT
        axis.textSize = 22f
        canvas.drawText(title, x0 + 2f, y0 + 24f, axis)
        axis.textSize = 18f
        canvas.drawText("%.2f %s".format(Locale.US, vMax, unit), x0 + 2f, top + 4f, axis)
        canvas.drawText("%.2f %s".format(Locale.US, vMin, unit), x0 + 2f, bottom + 4f, axis)

        for (i in 0..4) {
            val x = left + xSpan * i / 4.0
            canvas.drawLine(x.toFloat(), top, x.toFloat(), bottom, grid)
        }
        for (i in 0..3) {
            val y = top + ySpan * i / 3.0
            canvas.drawLine(left, y.toFloat(), right, y.toFloat(), grid)
        }

        val path = Path()
        samples.forEachIndexed { index, sample ->
            val x = px(index.toDouble() / (samples.size - 1))
            val y = py(sample.second)
            if (index == 0) path.moveTo(x, y) else path.lineTo(x, y)
        }
        canvas.drawPath(path, curvePaint)

        // 常量基准线：固定环宽 / 增益 1.0，便于一眼看出曲线是否起作用。
        val reference = if (title.startsWith("环宽")) 1.0 else 0.0
        if (vMin < reference && reference < vMax) {
            canvas.drawLine(left, py(reference), right, py(reference), flatPaint)
        }
    }
}
