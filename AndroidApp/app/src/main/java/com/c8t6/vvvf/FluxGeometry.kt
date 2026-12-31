package com.c8t6.vvvf

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.DashPathEffect
import android.graphics.Paint
import android.graphics.Path
import android.view.View
import java.util.Locale
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/* DSC 磁链边界预览，镜像固件 Core/Src/dtc.c 的 dsc_entry() 入口分区与 PC/dtc_geometry.py。
 * 18 态（edges=18）：参考矢量先做 (1+K)、√3(1−K) 变换再按 main/part 分区，
 *   边界 R(θ) = 1 / boundary(θ)，为 6 重对称的削角十八边形，半径 0.9584～1.0680。
 * 6 态（edges=6）：正六边形，内切圆半径 1、外接圆半径 2/√3，半径 1.0000～1.1547。
 * 所有函数纯几何，返回定子磁链平面内的 (x, y) 顶点列表，逆时针、首尾不重复。
 */
data class FluxVertex(val x: Double, val y: Double)

object DscGeometry {
    /** 与 Core/Src/dtc.c 的 DSC_K_Q28 = 0.83 * 2^28 同源。 */
    const val DSC_K = 0.83
    private val SQRT3 = sqrt(3.0)
    private val SQRT3_BY_2 = SQRT3 / 2.0
    // 入口分区单位向量表，与 dtc.c::s_entry_cs_q28 / s_entry_sn_q28 一致。
    private val ENTRY_CS = doubleArrayOf(1.0, 0.5, -0.5, -1.0, -0.5, 0.5)
    private val ENTRY_SN = doubleArrayOf(0.0, SQRT3_BY_2, SQRT3_BY_2, 0.0, -SQRT3_BY_2, -SQRT3_BY_2)

    /** 与固件 dsc_entry() 入口分区同构，返回 (state, boundary)。 */
    fun entry(alpha: Double, beta: Double, reverse: Boolean = false, is6: Boolean = false): Pair<Int, Double> {
        var a = alpha
        var b = beta
        if (reverse) {
            val ra = -0.5 * a - SQRT3_BY_2 * b
            val rb = -SQRT3_BY_2 * a + 0.5 * b
            a = ra
            b = rb
        }
        val u: Double
        val v: Double
        if (is6) {
            u = a
            v = b
        } else {
            u = (1.0 + DSC_K) * a + SQRT3 * (1.0 - DSC_K) * b
            v = (1.0 + DSC_K) * b - SQRT3 * (1.0 - DSC_K) * a
        }
        val main = when {
            v > 0.0 -> when {
                u > 0.0 && v < SQRT3 * u -> 0
                u < 0.0 && v <= -SQRT3 * u -> 2
                else -> 1
            }
            v < 0.0 -> when {
                u < 0.0 && -v < -SQRT3 * u -> 3
                u > 0.0 && -v <= SQRT3 * u -> 5
                else -> 4
            }
            else -> if (u >= 0.0) 0 else 3
        }
        val x = ENTRY_CS[main] * a + ENTRY_SN[main] * b
        val y = ENTRY_CS[main] * b - ENTRY_SN[main] * a
        val part = if (is6) 0 else when {
            y >= SQRT3 * x -> 2
            (2.0 - DSC_K) * y >= SQRT3 * DSC_K * x -> 1
            else -> 0
        }
        var boundary = SQRT3_BY_2 * x + 0.5 * y
        if (!is6) {
            when (part) {
                1 -> boundary = y / DSC_K
                2 -> boundary /= DSC_K
            }
        }
        var state = if (part == 0) main + 1 else 7 + 2 * main + part - 1
        if (reverse) {
            state = if (state <= 6) {
                if (state == 1) 1 else 8 - state
            } else {
                25 - state
            }
        }
        return state to boundary
    }

    /** 方向 theta（弧度）处磁链边界半径 R(θ) = 1 / boundary(θ)。 */
    fun boundaryRadius(theta: Double, edges: Int = DTC_EDGES_18): Double {
        val boundary = entry(cos(theta), sin(theta), false, edges == DTC_EDGES_6).second
        return if (boundary <= 1e-9) 0.0 else 1.0 / boundary
    }

    private fun stateAtDeg(deg: Double, is6: Boolean): Int {
        val rad = Math.toRadians(deg)
        return entry(cos(rad), sin(rad), false, is6).first
    }

    /** 二分求状态切换角，并返回切换点坐标。 */
    private fun transitionVertex(loStart: Double, hiStart: Double, prevState: Int, is6: Boolean): FluxVertex? {
        var lo = loStart
        var hi = hiStart
        repeat(48) {
            val mid = 0.5 * (lo + hi)
            if (stateAtDeg(mid, is6) == prevState) lo = mid else hi = mid
        }
        val rad = Math.toRadians(0.5 * (lo + hi))
        val boundary = entry(cos(rad), sin(rad), false, is6).second
        if (boundary <= 1e-9) return null
        val r = 1.0 / boundary
        return FluxVertex(r * cos(rad), r * sin(rad))
    }

    /** 生成 DSC 磁链边界顶点列表：18 态 18 顶点，6 态 6 顶点。 */
    fun buildTrajectory(edges: Int = DTC_EDGES_18, samples: Int = 720): List<FluxVertex> {
        val is6 = edges == DTC_EDGES_6
        val count = max(72, samples)
        val verts = ArrayList<FluxVertex>()
        // 从 0° 前一微小角度起步，使 0° 处的状态切换（首尾闭合顶点）也能被捕获。
        var prevDeg = -1e-4
        var prevState = stateAtDeg(prevDeg, is6)
        for (i in 0..count) {
            val deg = 360.0 * i / count
            val state = stateAtDeg(deg, is6)
            if (state != prevState) {
                val vertex = transitionVertex(prevDeg, deg, prevState, is6)
                if (vertex != null) {
                    val last = verts.lastOrNull()
                    if (last == null || hypot(vertex.x - last.x, vertex.y - last.y) > 1e-6) {
                        verts += vertex
                    }
                }
            }
            prevState = state
            prevDeg = deg
        }
        if (verts.size > 2 &&
            hypot(verts[0].x - verts.last().x, verts[0].y - verts.last().y) < 1e-6) {
            verts.removeAt(verts.size - 1)
        }
        if (verts.size >= 3) return verts
        // 退化分支：均匀采样边界本身。
        return (0 until count).map { i ->
            val rad = 2.0 * PI * i / count
            val r = boundaryRadius(rad, edges)
            FluxVertex(r * cos(rad), r * sin(rad))
        }
    }

    /** 返回边界半径 (最小, 最大)，用于界面提示当前轨迹尺度。 */
    fun radiusRange(edges: Int = DTC_EDGES_18, samples: Int = 360): Pair<Double, Double> {
        var lo = Double.MAX_VALUE
        var hi = 0.0
        for (i in 0 until samples) {
            val r = boundaryRadius(2.0 * PI * i / samples, edges)
            if (r < lo) lo = r
            if (r > hi) hi = r
        }
        return lo to hi
    }
}

/** 策略页 DSC 磁链边界预览，镜像 PC/dtc_geometry.py 与固件 dsc_entry()。 */
class FluxGeometryPreviewView(context: Context) : View(context) {
    /* 跟随当前 DTC 频段的磁链状态数：18 态或 6 态。 */
    var edges: Int = DTC_EDGES_18
        set(value) {
            field = if (value == DTC_EDGES_6) DTC_EDGES_6 else DTC_EDGES_18
            invalidate()
        }
    var edgesLabel: String = ""
        set(value) { field = value; invalidate() }

    private val p = Paint(Paint.ANTI_ALIAS_FLAG)
    private val dashed = DashPathEffect(floatArrayOf(6f, 6f), 0f)

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.WHITE)
        val w = width.toFloat()
        val h = height.toFloat()
        val pad = 26f
        val cx = w / 2f
        val cy = h / 2f - 6f
        val r = min(w - 2f * pad, h - 2f * pad) / 2f
        if (r <= 12f) return

        // 边界外接半径：按最大半径归一化，避免 6 态外接圆顶点（1.1547）被画布裁切。
        val maxExtent = if (edges == DTC_EDGES_6) 1.15471 else 1.06805
        val unit = r / maxExtent.toFloat()

        // 单位参考圆（R=1，边界内切圆附近）。
        p.style = Paint.Style.STROKE
        p.strokeWidth = 1f
        p.color = Color.rgb(187, 187, 187)
        p.pathEffect = dashed
        canvas.drawCircle(cx, cy, unit, p)
        p.pathEffect = null

        // 坐标轴。
        p.color = Color.rgb(224, 228, 232)
        p.strokeWidth = 1f
        canvas.drawLine(cx - r, cy, cx + r, cy, p)
        canvas.drawLine(cx, cy - r, cx, cy + r, p)

        val vertices = DscGeometry.buildTrajectory(edges)
        if (vertices.size >= 3) {
            val path = Path()
            vertices.forEachIndexed { i, v ->
                val x = cx + (v.x * unit).toFloat()
                val y = cy - (v.y * unit).toFloat()
                if (i == 0) path.moveTo(x, y) else path.lineTo(x, y)
            }
            path.close()
            p.style = Paint.Style.STROKE
            p.strokeWidth = 2.2f
            p.color = Color.rgb(180, 35, 24)
            canvas.drawPath(path, p)
            p.style = Paint.Style.FILL
            p.color = Color.rgb(23, 105, 170)
            vertices.forEach { v ->
                canvas.drawCircle(cx + (v.x * unit).toFloat(), cy - (v.y * unit).toFloat(), 2.2f, p)
            }
        }

        val range = DscGeometry.radiusRange(edges)
        p.style = Paint.Style.FILL
        p.color = Color.DKGRAY
        p.textSize = 11f
        p.textAlign = Paint.Align.CENTER
        canvas.drawText("DSC 边界 R(θ)=1/boundary  ·  R ∈ [%.4f, %.4f]".format(Locale.US, range.first, range.second),
            cx, 16f, p)
        val title = when {
            edgesLabel.isNotEmpty() -> edgesLabel
            edges == DTC_EDGES_6 -> "6 态磁链"
            else -> "18 态磁链"
        }
        canvas.drawText("%s边界（%d 顶点）".format(Locale.US, title, vertices.size), cx, h - 20f, p)
        p.color = Color.GRAY
        p.textSize = 9f
        canvas.drawText("与固件 dsc_entry() 入口分区同构：18 态削角十八边形 / 6 态正六边形", cx, h - 6f, p)
    }
}
