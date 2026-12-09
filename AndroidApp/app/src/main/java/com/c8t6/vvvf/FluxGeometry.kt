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

/**
 * 上位机侧磁链轨迹几何，与 PC/dtc_geometry.py 及固件
 * Core/Src/dtc.c::build_geometry() 同构。
 *
 * 轨迹不是画出来的多边形，而是 psi_s = ∫u_s dt 的积分：两电平逆变器只有
 * 六个相隔 60° 的有源电压矢量，因此每条边都与某个矢量平行，长度正比于
 * 该矢量的作用时间，拐点恰好出现在控制器切换矢量处。相邻边只能相差 ±60°。
 * 对简单闭合的 12c+6 轨迹，这必然产生 6c 个内折（凹）角与 +360° 净转角；
 * 单调矢量扫描在 c≥2 时违反该约束。
 *
 * 族：N = 12c + 6 = 6(2c+1)：c=0 → 6（六拍退化的六边形），c=1 → 18
 * （论文/APK 默认），c=2 → 30，c=3 → 42，c=4 → 54，c=5 → 66。
 * 每个 60° 扇区含 2c+1 个子段：j==c 为一条长边（平行六边形，宽
 * 60000 - 2c·FOLD），其余 2c 条为宽 FOLD 的短折边。作用矢量在相邻矢量
 * 间折返（foldPatternTurn），并在六边形顶点处退回 60°。c=1 复现 [s+4,s+5,s]。
 *
 * 线格式只携带 FOLD、半径与形状（边数+选项）；固件用定点运算重建整张
 * 顶点表并在 DTC 滞环 ISR 中运行。本模块镜像其构造，用于预览而非画正多边形。
 */
enum class FluxShape(val label: String, val perSide: Int, val vertexCount: Int) {
    HEX("六边形(6)", 1, 6),
    FOLDED18("内折18边(DTC)", 3, 18),
    FOLDED30("内折30边", 5, 30),
    FOLDED42("内折42边", 7, 42),
    FOLDED54("内折54边", 9, 54),
    FOLDED66("内折66边", 11, 66),
    CIRCLE("圆(参考)", 0, 360);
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

    // 固件 resolve_folds() 用 ticks = DTC_CONTROL_HZ * 10 / frequency_x10，
    // 此处沿用「除以 freqHz*10」的写法，故存 44100*10 而非 44100。
    const val DTC_TICKS_PER_SECOND = DTC_CONTROL_HZ * 10
    const val DTC_MIN_TICKS_PER_EDGE = 13        // 6 * 44100 / 20000，与固件一致
    const val FIRMWARE_MAX_EDGES = 66            // DTC_MAX_FOLDS = 5

    /**
     * 矢量切换规则，逐式移植 dtc.c::foldPatternTurn。
     * +1 = 切到下一个相邻矢量（凸角），-1 = 退回一个矢量（凹/折角），只允许 ±1。
     * k = 子段边界 0..2c，k==2c 为六边形顶点的内折。
     */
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

    /**
     * 每个子段相对 V_(s+5) 的矢量偏移，移植
     * dtc.c::build_fold_pattern / PC vector_offsets()，j==c 处偏移为 0。
     */
    fun vectorOffsets(c: Int): IntArray {
        val per = 2 * c + 1
        val off = IntArray(per)
        for (j in c + 1 until per) off[j] = off[j - 1] + foldPatternTurn(c, j - 1)
        for (j in c - 1 downTo 0) off[j] = off[j + 1] - foldPatternTurn(c, j)
        return off
    }

    /** 12c+6 边数 → 每个 60° 扇区的子段数 (2c+1)。 */
    fun edgesToPerSide(edges: Int): Int {
        require(edges == 6 || (edges > 6 && (edges - 6) % 12 == 0)) {
            "边数必须属于 12c+6 族（6/18/30/42/54/66/…）"
        }
        return if (edges == 6) 1 else 2 * ((edges - 6) / 12) + 1
    }

    /** 2c·FOLD < 60° 的 FOLD 上限，与固件 DTC_SetCommand() 及
     *  PC/dtc_geometry.py::max_fold_for_edges() 的钳制一致。 */
    fun maxFoldForEdges(edges: Int): Double {
        val c = (edges - 6) / 12
        if (c == 0) return 20.0
        return min(20.0, 59.999 / (2.0 * c))
    }

    fun buildForEdges(edges: Int, foldDeg: Double = 10.0,
                      radius: Double = 1.0): List<FluxVertex> =
        foldedHexagon(edgesToPerSide(edges), min(foldDeg, maxFoldForEdges(edges)), radius)

    /** AUTO：按基波频率复现固件 resolve_folds()，高频自然坍缩为 6 边。 */
    fun autoEdgesForFrequency(freqHz: Double): Int {
        val ticks = DTC_TICKS_PER_SECOND / (max(0.1, freqHz) * 10.0)
        var folds = 0
        for (k in 1..((FIRMWARE_MAX_EDGES - 6) / 12)) {
            if ((6 + 12 * k) * DTC_MIN_TICKS_PER_EDGE > ticks) break
            folds = k
        }
        return 6 + 12 * folds
    }

    fun polygonK(foldDeg: Double): Double = 1.0 - foldDeg / 60.0

    fun regularPolygon(n: Int, radius: Double = 1.0): List<FluxVertex> {
        require(n >= 3) { "多边形边数必须 >= 3" }
        return (0 until n).map { k ->
            val angle = 2.0 * PI * k / n
            FluxVertex(radius * cos(angle), radius * sin(angle))
        }
    }

    /**
     * 内折六边形族，镜像 PC/dtc_geometry.folded_hexagon 与固件
     * dtc.c::build_geometry()，由电压矢量切换推导而来。
     *
     * c = (perSide-1)/2，N = 6(2c+1)。每个 60° 扇区含 2c+1 段：
     * 中央 j==c 为长边 V_(s+5)，宽 (60000 - 2c·FOLD) mdeg；其余 2c 段为
     * 宽 FOLD 的短折边。作用矢量为 (s + 5 + vectorOffsets(c)[j]) % 6：
     * 在相邻矢量间折返，并在六边形顶点退回 60°。单调扫描
     * (s+5-c+j) 是错误的——c=2 时出现 180° 反转，c≥3 完全没有折。
     *
     * c=1 精确复现论文/APK 的 18 边 [s+4,s+5,s]。整族净转角 +360°、
     * 6c 个凹角、无非法转角、无自交。
     */
    fun foldedHexagon(perSide: Int = 3, foldDeg: Double = 10.0,
                      radius: Double = 1.0): List<FluxVertex> {
        var m = max(1, perSide)
        if (m % 2 == 0) m += 1   // 该族只允许奇数段数
        // c=0 也必须走电压矢量积分（V_(s+4)，宽 60°）；regularPolygon(6,1.0)
        // 半径不同，会破坏与固件表的三方尺度一致性。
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

    /** 精确复现 dtc.c::build_geometry() 的 c=1（论文/APK 18 边）。 */
    fun firmwareFolded18(foldDeg: Double): List<FluxVertex> = foldedHexagon(3, foldDeg, 1.0)

    fun build(shape: FluxShape, foldDeg: Double = 10.0, radius: Double = 1.0): List<FluxVertex> =
        if (shape == FluxShape.CIRCLE) regularPolygon(360, radius)
        else foldedHexagon(shape.perSide, min(foldDeg, maxFoldForEdges(shape.vertexCount)), radius)

    /** 去除相邻边产生的公共顶点重复。 */
    fun distinctVertices(vertices: List<FluxVertex>): List<FluxVertex> {
        val seen = HashSet<Pair<Long, Long>>()
        return vertices.filter { v ->
            val key = Math.round(v.x * 1e4) to Math.round(v.y * 1e4)
            seen.add(key)
        }
    }

    /**
     * 闭合 / 6 重对称残差。首末顶点的直线距离其实是最后一条边的长度（恒不为零），
     * 不是闭合判据；12c+6 族应逐扇区验证「后一扇区 = 前一扇区旋转 60°」。
     */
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

    /**
     * 预留扩展：序列化整张自定义顶点表。常规 12c+6 形状由固件根据
     * DTCGEONORM 的 FOLD + shape 字段重建并在 DTC ISR 中运行；顶点表
     * 仅在未来出现非 12c+6 形状时需要，当前固件不解析它。
     */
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
    /** 跟随当前 DTC 频段实际下发的 12c+6 边数，而非手动选的形状。 */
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
        canvas.drawText("与固件 12c+6 几何同构；固件按 FOLD+shape 重建并进入 ISR", cx, h - 6f, p)
    }
}
