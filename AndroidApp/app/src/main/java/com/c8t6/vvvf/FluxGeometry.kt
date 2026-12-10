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
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/* 磁链轨迹镜像 Core/Src/dtc.c::build_geometry() 与 PC/dtc_geometry.py。
 * psi_s = ∫u_s dt；六个有源电压矢量相隔 60°，相邻边只能 ±60° 步进。
 * 内部构造 N = 12c + 6 = 6(2c+1)，c=0 → 6，c=1 → 18；对外接口取 6/18/圆。
 * 每个 60° 扇区含 2c+1 段，j==c 为长边，其余为宽 FOLD 的折边。
 * 圆形轨迹由固件 SVPWM 矢量合成，按 30 等分参考圆进入滞环，线协议边数编码 1。
 */
enum class FluxShape(val label: String, val perSide: Int, val vertexCount: Int) {
    HEX("六边形(6)", 1, 6),
    FOLDED18("内折18边(DTC)", 3, 18),
    CIRCLE("圆形(SVPWM)", 0, 30);
}

data class FluxVertex(val x: Double, val y: Double)

object FluxGeometry {
    /** 固件 Core/Src/dtc.c 使用的空间矢量方向（DTC_ACTIVE_VECTOR_COUNT = 6）。 */
    private val ACTIVE_VECTOR_DIRS = arrayOf(
        1.0 to 0.0,
        0.5 to sqrt(3.0) / 2.0,
        -0.5 to sqrt(3.0) / 2.0,
        -1.0 to 0.0,
        -0.5 to -sqrt(3.0) / 2.0,
        0.5 to -sqrt(3.0) / 2.0
    )

    const val GEO_Q15 = 32768
    const val FIRMWARE_VERTEX_COUNT = 18

    /* 矢量切换规则；+1 相邻矢量，-1 折角，k = 子段边界 0..2c。 */
    fun foldPatternTurn(c: Int, k: Int): Int {
        val per = 2 * c + 1
        if (k == per - 1) return -1
        if (k < c) {
            val d = (c - 2) - k
            return if (d >= 0 && d % 2 == 0 && k >= 1) -1 else 1
        }
        val d = k - (c + 1)
        return if (d >= 0 && d % 2 == 0 && k <= per - 2) -1 else 1
    }

    /* 每个子段相对 V_(s+5) 的矢量偏移；j==c 处偏移为 0。 */
    fun vectorOffsets(c: Int): IntArray {
        val per = 2 * c + 1
        val off = IntArray(per)
        for (j in c + 1 until per) off[j] = off[j - 1] + foldPatternTurn(c, j - 1)
        for (j in c - 1 downTo 0) off[j] = off[j + 1] - foldPatternTurn(c, j)
        return off
    }

    /* 边数 → 每个 60° 扇区的子段数 (2c+1)。 */
    fun edgesToPerSide(edges: Int): Int {
        require(edges == 6 || (edges > 6 && (edges - 6) % 12 == 0)) {
            "边数必须属于 12c+6 族"
        }
        return if (edges == 6) 1 else 2 * ((edges - 6) / 12) + 1
    }

    /* 2c·FOLD < 60° 的 FOLD 上限。 */
    fun maxFoldForEdges(edges: Int): Double {
        val c = (edges - 6) / 12
        if (c == 0) return 20.0
        return min(20.0, 59.999 / (2.0 * c))
    }

    fun buildForEdges(edges: Int, foldDeg: Double = 10.0,
                      radius: Double = 1.0): List<FluxVertex> =
        if (edges == DTC_EDGES_CIRCLE) regularPolygon(30, radius)
        else foldedHexagon(edgesToPerSide(edges), min(foldDeg, maxFoldForEdges(edges)), radius)

    fun polygonK(foldDeg: Double): Double = 1.0 - foldDeg / 60.0

    fun regularPolygon(n: Int, radius: Double = 1.0): List<FluxVertex> {
        require(n >= 3) { "多边形边数必须 >= 3" }
        return (0 until n).map { k ->
            val angle = 2.0 * PI * k / n
            FluxVertex(radius * cos(angle), radius * sin(angle))
        }
    }

    /* 内折六边形族；c = (perSide-1)/2，j==c 为长边，其余为短折边。 */
    fun foldedHexagon(perSide: Int = 3, foldDeg: Double = 10.0,
                      radius: Double = 1.0): List<FluxVertex> {
        var m = max(1, perSide)
        if (m % 2 == 0) m += 1
        require(foldDeg in 0.0..30.0) { "FOLD 必须位于 [0, 30] 度" }
        val fold = foldDeg * 1000.0                 // mdeg
        val c = (m - 1) / 2
        val straight = 60000.0 - 2.0 * c * fold
        require(straight > 0.0) { "FOLD 过大：2c·FOLD 必须 < 60°" }
        val off = vectorOffsets(c)
        val points = ArrayList<FluxVertex>(6 * m)
        var cx = 0.0
        var cy = 0.0
        var x = 0.0
        var y = 0.0
        val total = 6 * m
        for (i in 0 until total) {
            points.add(FluxVertex(x, y))
            cx += x
            cy += y
            val s = (i / m) % 6
            val j = i % m
            val vector = if (c == 0) (s + 4) % 6 else (s + 5 + off[j]) % 6
            val widthMilliDeg = if (j == c) straight else fold
            val (vx, vy) = ACTIVE_VECTOR_DIRS[vector]
            val w = Math.toRadians(widthMilliDeg / 1000.0)
            x += vx * w
            y += vy * w
        }
        cx /= total
        cy /= total
        return points.map { v -> FluxVertex((v.x - cx) * radius, (v.y - cy) * radius) }
    }

    /* c=1 的固件几何。 */
    fun firmwareFolded18(foldDeg: Double): List<FluxVertex> = foldedHexagon(3, foldDeg, 1.0)

    fun build(shape: FluxShape, foldDeg: Double = 10.0, radius: Double = 1.0): List<FluxVertex> =
        if (shape == FluxShape.CIRCLE) regularPolygon(30, radius)
        else foldedHexagon(shape.perSide, min(foldDeg, maxFoldForEdges(shape.vertexCount)), radius)

    /* 去除公共顶点重复。 */
    fun distinctVertices(vertices: List<FluxVertex>): List<FluxVertex> {
        val seen = HashSet<Pair<Long, Long>>()
        return vertices.filter { v ->
            val key = Math.round(v.x * 1e4) to Math.round(v.y * 1e4)
            seen.add(key)
        }
    }

    /* 6 重对称残差；逐扇区验证后一扇区为前一扇区旋转 60°。 */
    fun closureResidual(vertices: List<FluxVertex>): Double {
        val n = vertices.size
        if (n < 2) return 0.0
        if (n % 6 != 0) {
            val first = vertices.first()
            val last = vertices.last()
            return hypot(last.x - first.x, last.y - first.y)
        }
        val m = n / 6
        val cos60 = 0.5
        val sin60 = sqrt(3.0) / 2.0
        var worst = 0.0
        for (sector in 0 until 5) {
            for (j in 0 until m) {
                val p = vertices[sector * m + j]
                val q = vertices[(sector + 1) * m + j]
                val rx = p.x * cos60 - p.y * sin60
                val ry = p.x * sin60 + p.y * cos60
                worst = max(worst, hypot(q.x - rx, q.y - ry))
            }
        }
        return worst
    }

    fun onCircleResidual(vertices: List<FluxVertex>, radius: Double = 1.0): Double =
        vertices.maxOfOrNull { abs(hypot(it.x, it.y) - radius) } ?: 0.0

    fun asQ15(vertices: List<FluxVertex>, scale: Double = 1.0): List<Int> =
        vertices.flatMap { listOf(
            Math.round(it.x * scale * GEO_Q15).toInt(),
            Math.round(it.y * scale * GEO_Q15).toInt()
        ) }

    /* 自定义顶点表序列化；当前固件不解析，仅保留协议扩展位。 */
    fun protoDtcGeoTable(vertices: List<FluxVertex>, radiusNormX1000: Int = 1000): String {
        val parts = mutableListOf("DTCGEOTABLE", vertices.size.toString())
        parts.addAll(asQ15(vertices).map { it.toString() })
        parts.add(radiusNormX1000.toString())
        return parts.joinToString(",")
    }
}

/** 策略页理论磁链轨迹预览，镜像 PC/strategy_editor.py。 */
class FluxGeometryPreviewView(context: Context) : View(context) {
    var shape: FluxShape = FluxShape.FOLDED18
        set(value) { field = value; invalidate() }
    var foldDeg: Double = 10.0
        set(value) { field = value.coerceIn(0.0, 20.0); invalidate() }
    var radius: Double = 1.0
        set(value) { field = value; invalidate() }
    var showFirmwareReference: Boolean = false
        set(value) { field = value; invalidate() }
    /* 跟随当前 DTC 频段下发的边数。 */
    var followEdges: Boolean = false
        set(value) { field = value; invalidate() }
    var edges: Int = 18
        set(value) { field = value; invalidate() }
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
        val cy = h / 2f - 4f
        val r = min(w - 2f * pad, h - 2f * pad) / 2f
        if (r <= 12f) return

        // 参考圆。预览始终归一化到半径 1，避免配置的 R>1 溢出画布；R 显示在标题中。
        p.style = Paint.Style.STROKE
        p.strokeWidth = 1f
        p.color = Color.rgb(187, 187, 187)
        p.pathEffect = dashed
        canvas.drawCircle(cx, cy, r, p)
        p.pathEffect = null

        // 可选：与精确的固件 18 边几何做虚线对比。
        if (showFirmwareReference) {
            val fw = FluxGeometry.firmwareFolded18(foldDeg.coerceIn(0.0, 20.0))
            val fwScale = fw.maxOfOrNull { hypot(it.x, it.y) } ?: 1.0
            if (fwScale > 1e-9) {
                val path = Path()
                fw.forEachIndexed { i, v ->
                    val x = cx + (v.x / fwScale * r).toFloat()
                    val y = cy - (v.y / fwScale * r).toFloat()
                    if (i == 0) path.moveTo(x, y) else path.lineTo(x, y)
                }
                path.close()
                p.color = Color.rgb(120, 144, 156)
                p.strokeWidth = 1.2f
                p.pathEffect = dashed
                canvas.drawPath(path, p)
                p.pathEffect = null
            }
        }

        // 坐标轴。
        p.color = Color.rgb(224, 228, 232)
        p.strokeWidth = 1f
        canvas.drawLine(cx - r, cy, cx + r, cy, p)
        canvas.drawLine(cx, cy - r, cx, cy + r, p)

        val vertices = FluxGeometry.distinctVertices(
            if (followEdges) FluxGeometry.buildForEdges(edges, foldDeg, 1.0)
            else FluxGeometry.build(shape, foldDeg, 1.0)
        )
        if (vertices.size >= 3) {
            val path = Path()
            vertices.forEachIndexed { i, v ->
                val x = cx + (v.x * r).toFloat()
                val y = cy - (v.y * r).toFloat()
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
                canvas.drawCircle(cx + (v.x * r).toFloat(), cy - (v.y * r).toFloat(), 2.2f, p)
            }
        }

        p.style = Paint.Style.FILL
        p.color = Color.DKGRAY
        p.textSize = 11f
        p.textAlign = Paint.Align.CENTER
        canvas.drawText("POLYGON_K = %.6f  ·  FOLD = %.1f°".format(Locale.US,
            FluxGeometry.polygonK(foldDeg), foldDeg), cx, 16f, p)
        p.textSize = 11f
        val title = if (followEdges) {
            if (edgesLabel.isNotEmpty()) edgesLabel else "内折${edges}边"
        } else shape.label
        canvas.drawText("%s（%d 顶点，R=%.2f n.u.）".format(Locale.US,
            title, vertices.size, radius), cx, h - 20f, p)
        p.color = Color.GRAY
        p.textSize = 9f
        canvas.drawText("三种轨迹均可下发；圆形按固件 30 等分参考圆绘制", cx, h - 6f, p)
    }
}
