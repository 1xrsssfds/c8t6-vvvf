package com.c8t6.vvvf

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.graphics.RectF
import android.view.MotionEvent
import android.view.View
import java.util.ArrayDeque
import java.util.Locale
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.log10
import kotlin.math.max
import kotlin.math.min

class SpeedometerView(context: Context) : View(context) {
    var speedKmh: Double = 0.0
        set(value) { field = if (value.isFinite()) max(0.0, value) else 0.0; invalidate() }
    private val p = Paint(Paint.ANTI_ALIAS_FLAG)
    private fun point(cx: Float, cy: Float, r: Float, deg: Double): Pair<Float, Float> {
        val a = Math.toRadians(deg)
        return (cx + r * kotlin.math.cos(a)).toFloat() to (cy - r * kotlin.math.sin(a)).toFloat()
    }
    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val w = width.toFloat(); val h = height.toFloat()
        val cx = w / 2f; val cy = h * 0.56f
        val r = min(w * 0.41f, h * 0.78f).coerceAtLeast(70f)
        p.color = Color.rgb(7, 9, 11); p.style = Paint.Style.FILL
        canvas.drawCircle(cx, cy, r + 13, p)
        p.color = Color.rgb(162, 172, 180); canvas.drawCircle(cx, cy, r + 7, p)
        p.color = Color.rgb(245, 242, 229); canvas.drawCircle(cx, cy, r, p)
        p.style = Paint.Style.STROKE; p.strokeWidth = 2f; p.color = Color.DKGRAY
        canvas.drawCircle(cx, cy, r, p); p.style = Paint.Style.FILL
        for (v in 0..120 step 2) {
            val a = 225.0 - 270.0 * v / 120.0
            val major = v % 20 == 0; val medium = v % 10 == 0
            val outer = point(cx, cy, r * .91f, a)
            val inner = point(cx, cy, r * (if (major) .74f else if (medium) .80f else .84f), a)
            p.color = Color.rgb(25, 28, 30); p.strokeWidth = if (major) 3f else 1.4f
            canvas.drawLine(inner.first, inner.second, outer.first, outer.second, p)
            if (major) {
                val label = point(cx, cy, r * .62f, a)
                p.textSize = max(11f, r * .105f); p.typeface = android.graphics.Typeface.DEFAULT_BOLD
                p.textAlign = Paint.Align.CENTER
                canvas.drawText(v.toString(), label.first, label.second + p.textSize / 3f, p)
            }
        }
        val dialSpeed = min(120.0, speedKmh)
        val angle = 225.0 - 270.0 * dialSpeed / 120.0
        val tip = point(cx, cy, r * .60f, angle)
        val tail = point(cx, cy, r * .13f, angle + 180.0)
        p.color = Color.rgb(165, 31, 37); p.strokeWidth = 5f; p.strokeCap = Paint.Cap.ROUND
        canvas.drawLine(tail.first, tail.second, tip.first, tip.second, p)
        p.color = Color.rgb(35, 38, 41); canvas.drawCircle(cx, cy, 7f, p)
        p.color = Color.rgb(15, 18, 20); p.textAlign = Paint.Align.CENTER
        p.textSize = max(18f, r * .15f); p.typeface = android.graphics.Typeface.DEFAULT_BOLD
        canvas.drawText("%.1f".format(speedKmh), cx, cy + r * .31f, p)
        p.textSize = max(11f, r * .085f); canvas.drawText("km/h", cx, cy + r * .50f, p)
        if (speedKmh > 120.0) {
            p.color = Color.rgb(255, 209, 102); p.textSize = 11f
            canvas.drawText("超出表盘量程 120 km/h", cx, h - 5, p)
        }
    }
}

data class TelemetrySample(val timeMs: Long, val frequencyHz: Double, val ratio: Double, val modeId: Int,
                          val waveformId: Int, val carrierHz: Double, val iu: Double, val iv: Double,
                          val iw: Double, val busV: Double, val temperatureC: Double)

class CurrentWaveformView(context: Context) : View(context) {
    var samples: List<TelemetrySample> = emptyList(); private set
    var windowMs: Int = 2000
    var autoRange: Boolean = true
    var currentRangeA: Double = 5.0
    var busRangeV: Double = 50.0
    private val p = Paint(Paint.ANTI_ALIAS_FLAG)
    private val laneColors = intArrayOf(Color.rgb(194,65,12), Color.rgb(21,128,61), Color.rgb(29,78,216), Color.rgb(124,58,237))
    private val names = arrayOf("U 相电流 Iu", "V 相电流 Iv", "W 相电流 Iw", "母线电压 Vdc")
    private var lastRangeUpdate = Long.MIN_VALUE
    private val ranges = doubleArrayOf(1.0, 1.0, 1.0, 1.0)

    fun setSamples(list: List<TelemetrySample>) { samples = list; invalidate() }
    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.WHITE)
        val left = 78f; val right = width - 20f; val top = 18f; val bottom = height - 38f
        if (right <= left || bottom <= top) return
        val laneGap = 10f; val laneH = (bottom - top - laneGap * 3f) / 4f
        val latest = samples.lastOrNull()?.timeMs ?: android.os.SystemClock.elapsedRealtime()
        val start = latest - windowMs
        val visible = samples.filter { it.timeMs in start..latest }
        val sampleVals = arrayOf(
            visible.map { it.iu }, visible.map { it.iv }, visible.map { it.iw }, visible.map { it.busV }
        )
        val now = android.os.SystemClock.elapsedRealtime()
        if (autoRange && (lastRangeUpdate == Long.MIN_VALUE || now - lastRangeUpdate > 400)) {
            for (i in 0..3) {
                if (sampleVals[i].isEmpty()) continue
                val peak = if (i < 3) sampleVals[i].maxOf { abs(it) } else sampleVals[i].maxOrNull() ?: 1.0
                val target = ladder(if (i < 3) max(1e-3, peak * 1.15) else max(1e-3, peak * 1.15))
                if (target > ranges[i] || target < ranges[i] * .5) ranges[i] = target
            }
            lastRangeUpdate = now
        } else if (!autoRange) {
            ranges[0] = currentRangeA; ranges[1] = currentRangeA; ranges[2] = currentRangeA; ranges[3] = busRangeV
        }
        for (i in 0..10) {
            val x = left + (right - left) * i / 10f
            p.color = Color.rgb(230,234,238); p.strokeWidth = 1f
            canvas.drawLine(x, top, x, bottom, p)
            p.color = Color.DKGRAY; p.textSize = 10f; p.textAlign = Paint.Align.CENTER
            canvas.drawText("%.0f".format(windowMs * i / 10.0), x, bottom + 15f, p)
        }
        for (lane in 0..3) {
            val y0 = top + lane * (laneH + laneGap); val y1 = y0 + laneH
            p.color = Color.rgb(216,222,228); p.style = Paint.Style.STROKE; p.strokeWidth = 1f
            canvas.drawRect(left, y0, right, y1, p); p.style = Paint.Style.FILL
            p.color = laneColors[lane]; p.textSize = 12f; p.textAlign = Paint.Align.LEFT
            p.typeface = android.graphics.Typeface.DEFAULT_BOLD
            canvas.drawText("${names[lane]} (${if (lane == 3) "V" else "A"})", left + 5f, y0 + 14f, p)
            val span = max(1e-3, ranges[lane]); val low = if (lane == 3) 0.0 else -span; val high = span
            fun yFor(v: Double): Float = y1 - ((v.coerceIn(low, high) - low) / (high - low)).toFloat() * laneH
            p.color = Color.LTGRAY; p.pathEffect = android.graphics.DashPathEffect(floatArrayOf(5f,4f),0f)
            canvas.drawLine(left, yFor(0.0), right, yFor(0.0), p); p.pathEffect = null
            p.color = Color.DKGRAY; p.textAlign = Paint.Align.RIGHT; p.textSize = 9f
            canvas.drawText("%.2f".format(high), left - 5f, y0 + 8f, p)
            canvas.drawText("%.2f".format(low), left - 5f, y1, p)
            canvas.drawText("0", left - 5f, yFor(0.0) + 3f, p)
            val values = when (lane) { 0 -> visible.map { it.iu }; 1 -> visible.map { it.iv }; 2 -> visible.map { it.iw }; else -> visible.map { it.busV } }
            if (visible.size >= 2) {
                // Min/max pixel decimation keeps fast telemetry responsive and preserves narrow peaks.
                val pixelCount = max(2, (right - left).toInt())
                val mins = DoubleArray(pixelCount) { Double.POSITIVE_INFINITY }
                val maxs = DoubleArray(pixelCount) { Double.NEGATIVE_INFINITY }
                for (s in visible) {
                    val px = (((s.timeMs - start).toDouble() / windowMs) * pixelCount).toInt()
                    if (px !in 0 until pixelCount) continue
                    val v = when (lane) { 0 -> s.iu; 1 -> s.iv; 2 -> s.iw; else -> s.busV }
                    mins[px] = min(mins[px], v); maxs[px] = max(maxs[px], v)
                }
                val path = Path(); var started = false
                for (px in 0 until pixelCount) {
                    if (!mins[px].isFinite()) continue
                    val x = left + px + .5f
                    if (!started) { path.moveTo(x, yFor(mins[px])); started = true } else path.lineTo(x, yFor(mins[px]))
                    path.lineTo(x, yFor(maxs[px]))
                }
                p.color = laneColors[lane]; p.strokeWidth = 1.5f; p.style = Paint.Style.STROKE
                canvas.drawPath(path, p); p.style = Paint.Style.FILL
                val last = values.lastOrNull()
                if (last != null) {
                    p.textAlign = Paint.Align.RIGHT; p.typeface = android.graphics.Typeface.DEFAULT_BOLD
                    p.color = laneColors[lane]; p.textSize = 11f
                    canvas.drawText("%.3f %s".format(last, if (lane == 3) "V" else "A"), right - 5f, y0 + 14f, p)
                }
            }
        }
        p.color = Color.DKGRAY; p.textAlign = Paint.Align.CENTER; p.textSize = 10f
        canvas.drawText("滚动时间窗 ${windowMs} ms（右端为最新采样）", (left + right) / 2f, height - 6f, p)
        if (visible.isEmpty()) {
            p.color = Color.GRAY; p.textSize = 13f
            canvas.drawText("等待遥测数据；连接控制器并启动遥测采集", (left+right)/2f, (top+bottom)/2f, p)
        }
    }
    private fun ladder(v: Double): Double {
        if (!v.isFinite() || v <= 0) return 1.0
        val e = floor(log10(v)); val base = Math.pow(10.0, e)
        for (m in doubleArrayOf(1.0,2.0,5.0)) if (m * base >= v) return m * base
        return 10.0 * base
    }
}

/** Sentinel level for a confirmed acquisition gap (lost frames / stream reset). */
internal const val SCOPE_GAP_LEVEL = Int.MIN_VALUE

data class ScopePoint(val time: Double, val level: Int)
data class ScopeMarker(val time: Double, val level: Int)
data class ScopeExportRow(val mode: String, val time: Double, val dutyU: Int, val dutyV: Int,
                         val dutyW: Int, val periodUs: Int, val marker: Int, val state: Int,
                         val modeCode: Int)

/** A single normalized flux-linkage locus sample in the alpha-beta plane. */
data class FluxSample(val t: Double, val alpha: Double, val beta: Double)

/**
 * Snapshot of the captured waveform plus the normalized flux-linkage locus
 * reconstructed from the gate-state stream. The flux trajectory is dimensionless
 * (unit switch-vector integrated over 2500 us per normalized unit); it does not
 * depend on the DC-link voltage and matches the PC host's trajectory window.
 */
data class ScopeSnapshot(val points: List<ScopePoint>, val markers: List<ScopeMarker>, val now: Double,
                         val modeName: String, val active: Boolean, val windowMs: Int,
                         val expectedFundamentalHz: Double = 0.0,
                         val fluxTrajectory: List<FluxSample> = emptyList(),
                         val droppedFrames: Long = 0L,
                         val gapCount: Long = 0L,
                         /** Time of the newest REAL sample; excludes wall-clock idle extrapolation. */
                         val lastSampleTime: Double = 0.0)

/**
 * Newest U-V zero crossing that may anchor a phase-locked sweep. A marker whose
 * whole display window has been acquired is preferred, so a steady stream shows
 * a stable picture. Real edges never expire (the old artificial max-age pinned
 * irregular DTC hysteresis streams to one frozen screen), and an older marker
 * is never returned so the picture cannot jump backwards. Before the first
 * complete window the newest marker is used anyway. Null means "no usable
 * crossing"; the caller then holds the last locked window (or the frozen first
 * screen) rather than sliding past the acquired data.
 *
 * Top-level (not a View member) so the regression can be covered by JVM tests.
 */
internal fun chooseScopeTrigger(markers: List<ScopeMarker>, now: Double, windowS: Double,
                                notBefore: Double?): ScopeMarker? {
    if (windowS <= 0.0 || markers.isEmpty()) return null
    val eps = 1e-9
    val completeEnd = now - windowS
    val floor = (notBefore ?: -1e18) - eps
    for (i in markers.indices.reversed()) {
        val m = markers[i]
        if (m.time < floor || m.time > now + eps) continue
        if (m.time <= completeEnd + eps) return m
    }
    if (notBefore == null) {
        for (i in markers.indices.reversed()) {
            val m = markers[i]
            if (m.time >= floor && m.time <= now + eps) return m
        }
    }
    return null
}

/**
 * Resolve the visible window start and the last time that may actually be drawn.
 *
 * A held trigger never expires: a stalled stream keeps the last locked window
 * instead of free-running with wall-clock time (which used to stretch the final
 * level into a fabricated long pulse). Before the first marker the first
 * acquisition is frozen at t=0. Legacy firmware with no markers at all gets a
 * time-based fallback after 2 s so the display cannot freeze permanently.
 * [dataEnd] is always clamped to the newest real sample, never to wall time.
 *
 * Top-level pure function so these regressions are covered by JVM tests.
 */
internal fun scopeViewWindow(anchor: Double?, active: Boolean, now: Double,
                             windowS: Double, lastSampleTime: Double,
                             markerSeen: Boolean): Pair<Double, Double> {
    val neverTriggered = !markerSeen && lastSampleTime > max(2.0, windowS * 3.0)
    val start = when {
        anchor != null -> anchor
        active && !neverTriggered -> 0.0
        else -> max(0.0, now - windowS)
    }
    val end = start + windowS
    return start to max(start, min(end, lastSampleTime))
}

/** Retains actual switching states and U-V phase markers from the firmware's CRC-protected binary stream. */
class ScopeAcquisition {
    private val trace = ArrayDeque<ScopePoint>()
    private val markers = ArrayDeque<ScopeMarker>()
    private val exportRows = ArrayDeque<ScopeExportRow>()
    private var absTime = 0.0
    private var origin = 0.0
    private var level = 0
    private var lastSequence: Int? = null
    private var lastDropped: Int? = null
    private var streamModeCode = 0
    var coreClockHz = 72_000_000.0
    var eventTickCycles = 1
    var active = false
    var windowMs = 100
    @Volatile var expectedFundamentalHz: Double = 0.0
    var triggerStart: Double? = null
    var triggerLevel = 0
    var droppedCount = 0L
    var gapCount = 0L
        private set
    private var lastSampleTime = 0.0

    // --- Flux-linkage trajectory reconstruction (mirrors the PC host) ---
    private val fluxTraj = ArrayDeque<FluxSample>()
    private var fluxAlpha = 0.0
    private var fluxBeta = 0.0
    private var prevEdgeState: Int? = null
    private var prevEdgeT: Double? = null
    /** Rolling window for the flux locus, in milliseconds. */
    var fluxWindowMs = 3000
    private val fluxCap = 100000

    // Two clocks are involved: the MCU timestamps every edge on its own cycle
    // counter, while the host only knows when a packet arrived. Advancing the
    // sweep by elapsed wall time is what keeps a constant level scrolling and
    // keeps the trigger window moving when no switching edge occurs. The cap
    // stops the display window drifting far past the acquired data, which would
    // otherwise leave the scope empty when switching resumes (mirrors PC host).
    private var lastPacketWallMs = 0L
    private var displayNow = 0.0
    private val idleAdvanceMaxS = 0.25
    // System.nanoTime (not android.os.SystemClock) keeps ScopeAcquisition usable
    // in plain JVM unit tests and is monotonic on the device as well.
    private fun wallMs(): Long = System.nanoTime() / 1_000_000L

    @Synchronized fun begin(window: Int, coreClock: Double, tickCycles: Int) {
        active = true; windowMs = window.coerceIn(0,100); coreClockHz = max(1.0, coreClock)
        eventTickCycles = max(1, tickCycles); clearCapture(true)
    }
    @Synchronized fun stop() { active = false }
    @Synchronized fun clearCapture(clearExport: Boolean) {
        absTime = 0.0; origin = 0.0; level = 0; lastSequence = null; lastDropped = null
        trace.clear(); trace.add(ScopePoint(0.0,0)); markers.clear(); triggerStart = null; triggerLevel = 0
        fluxAlpha = 0.0; fluxBeta = 0.0; prevEdgeState = null; prevEdgeT = null; fluxTraj.clear()
        lastPacketWallMs = wallMs(); displayNow = 0.0
        lastSampleTime = 0.0
        if (clearExport) { exportRows.clear(); gapCount = 0L }
    }
    /**
     * Non-destructive discontinuity handling, mirroring the PC host fix.
     * Keeps the reconstructed flux locus and the line-voltage trace; only the
     * pending gate edge is invalidated so its gap-spanning dt is not integrated.
     * The old code called clearCapture() here, which wiped the entire flux
     * trajectory on EVERY dropped/re-synced frame; in a lossy ("messy") stream
     * that happened constantly, so the locus never accumulated past a few points.
     */
    private fun softGap() {
        prevEdgeState = null
        prevEdgeT = null
    }

    /**
     * Explicitly mark a confirmed acquisition discontinuity in the trace. Without
     * this marker the level before the lost frames was joined directly to the
     * level after them, which drew a single fabricated long pulse across the gap.
     */
    private fun markGap() {
        val t = max(0.0, absTime - origin)
        val previous = trace.peekLast()
        val markerTime = if (previous != null && kotlin.math.abs(previous.time - t) < 1e-9) t + 1e-9 else t
        trace.addLast(ScopePoint(markerTime, SCOPE_GAP_LEVEL))
        gapCount++
    }

    @Synchronized fun process(packet: C8Protocol.WavePacket) {
        // Wall-clock baseline for the live sweep. Between packets - or while the
        // output holds a constant level and produces no edges - the display still
        // has to advance, otherwise the waveform appears frozen.
        lastPacketWallMs = wallMs()
        if (packet.type == 0x7F) {
            val reportedMode = packet.payload.firstOrNull()?.toInt()?.and(0xFF) ?: 0
            streamModeCode = reportedMode
            softGap()
            if (reportedMode == 0) {
                // Firmware reports "no active capture engine / no output".
                // Start from a zero-level baseline instead of holding the last
                // switching pattern, which would otherwise look like a frozen
                // and then stretched waveform (PC host resets its view here).
                trace.clear()
                trace.add(ScopePoint(max(0.0, absTime - origin), 0))
                markers.clear()
                triggerStart = null
                triggerLevel = 0
                level = 0
            } else {
                // A mode (re)start is still a discontinuity for the trace, but
                // the flux locus and export rows are intentionally retained.
                markGap()
            }
            return
        }
        val packetMode = when (packet.type) { 1 -> 2; 2 -> 1; 3 -> 3; else -> 0 }
        if (packetMode == 0) return
        if (streamModeCode != 0 && streamModeCode != packetMode && trace.size > 1) clearCapture(false)
        streamModeCode = packetMode
        val previous = lastSequence
        val prevDropped = lastDropped
        val discontinuity = (previous != null && packet.sequence != ((previous + 1) and 0xFFFF)) ||
            (prevDropped != null && packet.dropped != prevDropped)
        lastSequence = packet.sequence; lastDropped = packet.dropped
        // A dropped / re-synced frame used to call clearCapture() here, wiping the
        // flux locus and the line-voltage trace on EVERY lossy packet - that is the
        // "waveform blinks out and the flux trajectory jumps" symptom. We now keep
        // the already-built locus and only flag the next edge as a gap boundary.
        if (discontinuity) { droppedCount++; softGap(); markGap() }
        when (packet.type) {
            1 -> processPwm(packet)
            2 -> processEvents(packet)
            3 -> processDtcCompact(packet)
        }
        val windowS = max(0.001, windowMs / 1000.0)
        val expectedPeriod = if (expectedFundamentalHz.isFinite() && expectedFundamentalHz > 0.0)
            1.0 / expectedFundamentalHz else 1.0
        // Retain enough history to bridge at least one complete fundamental cycle.
        // A fixed 5 s buffer silently loses the first phase marker at very low f.
        val keepSeconds = max(5.0, max(windowS * 4.0, expectedPeriod * 1.6)).coerceAtMost(120.0)
        val cutoff = absTime - keepSeconds
        while (trace.size > 2 && trace.peekFirst().time < cutoff) trace.removeFirst()
        while (markers.isNotEmpty() && markers.peekFirst().time < cutoff) markers.removeFirst()
        while (exportRows.size > 200_000) exportRows.removeFirst()
        val fluxKeepS = max(0.1, fluxWindowMs / 1000.0)
        val fluxCutoff = absTime - fluxKeepS
        while (fluxTraj.size > 2 && fluxTraj.peekFirst().t < fluxCutoff) fluxTraj.removeFirst()
        while (fluxTraj.size > fluxCap) fluxTraj.removeFirst()
        // Only real acquired samples advance this clock; displayNow may still
        // advance by wall time, but must never be used to fabricate a level.
        lastSampleTime = max(0.0, absTime - origin)
    }

    /** Unit-magnitude alpha-beta active-vector direction for a 3-bit bridge state. */
    private fun fluxVoltageVector(state: Int): Pair<Double, Double> {
        val va = if (state and 0x01 != 0) 0.5 else -0.5
        val vb = if (state and 0x02 != 0) 0.5 else -0.5
        val vc = if (state and 0x04 != 0) 0.5 else -0.5
        val vAlpha = (2.0 / 3.0) * (va - 0.5 * vb - 0.5 * vc)
        val vBeta = (vb - vc) / Math.sqrt(3.0)
        return 1.5 * vAlpha to 1.5 * vBeta
    }

    /** Normalized alpha-beta average vector for one PWM carrier (all three captured duties). */
    private fun fluxPwmVoltageVector(du: Int, dv: Int, dw: Int): Pair<Double, Double> {
        val va = du / 255.0 - 0.5
        val vb = dv / 255.0 - 0.5
        val vc = dw / 255.0 - 0.5
        val vAlpha = (2.0 / 3.0) * (va - 0.5 * vb - 0.5 * vc)
        val vBeta = (vb - vc) / Math.sqrt(3.0)
        return 1.5 * vAlpha to 1.5 * vBeta
    }
    private fun addLevel(time: Double, newLevel: Int) {
        val v = newLevel.coerceIn(-1,1)
        if (trace.isEmpty() || trace.peekLast().level != v) trace.addLast(ScopePoint(max(0.0,time-origin),v))
        level = v
    }
    private fun addMarker(t: Double, markerLevel: Int) {
        markers.addLast(ScopeMarker(max(0.0,t-origin), markerLevel.coerceIn(-1,1)))
        while (markers.size > 512) markers.removeFirst()
    }
    private fun processPwm(packet: C8Protocol.WavePacket) {
        for (i in 0 until packet.count) {
            val b = packet.payload; val off = i * 5
            val du = b[off].toInt() and 0xFF; val dv = b[off+1].toInt() and 0xFF; val dw = b[off+2].toInt() and 0xFF
            // Firmware PWM v2 record: U duty, V duty, W duty, period_lo, period_hi.
            val periodWord = (b[off+3].toInt() and 0xFF) or ((b[off+4].toInt() and 0xFF) shl 8)
            val marker = (periodWord and 0x8000) != 0
            val periodUs = max(1, periodWord and 0x7FFF)
            val start = absTime
            var u = if (du > 0) 1 else 0; var v = if (dv > 0) 1 else 0
            if (marker) addMarker(start-origin, u-v)
            addLevel(start, u-v)
            val period = periodUs / 1_000_000.0
            val edges = mutableListOf<Triple<Double,Int,Int>>()
            val uf = du / 255.0; val vf = dv / 255.0
            if (uf > 0.0 && uf < 1.0) { edges += Triple(period * uf * .5,0,0); edges += Triple(period * (1.0-uf*.5),0,1) }
            if (vf > 0.0 && vf < 1.0) { edges += Triple(period * vf * .5,1,0); edges += Triple(period * (1.0-vf*.5),1,1) }
            edges.sortBy { it.first }
            var idx = 0
            while (idx < edges.size) {
                val t = edges[idx].first
                while (idx < edges.size && abs(edges[idx].first-t) < 1e-12) {
                    val e = edges[idx]; if (e.second == 0) u=e.third else v=e.third; idx++
                }
                addLevel(start+t,u-v)
            }
            exportRows.addLast(ScopeExportRow("PWM",start-origin,du,dv,dw,periodUs,if(marker)1 else 0,0,streamModeCode))
            // Flux-linkage reconstruction: integrate the per-carrier average switch vector.
            absTime += period
            val (fva, fvb) = fluxPwmVoltageVector(du, dv, dw)
            fluxAlpha += fva * periodUs / 2500.0
            fluxBeta += fvb * periodUs / 2500.0
            fluxTraj.addLast(FluxSample(absTime, fluxAlpha, fluxBeta))
        }
    }
    private fun processEvents(packet: C8Protocol.WavePacket) {
        for (i in 0 until packet.count) {
            val word = (packet.payload[i*2].toInt() and 0xFF) or ((packet.payload[i*2+1].toInt() and 0xFF) shl 8)
            val deltaTicks = (word ushr 5) and 0x07FF
            val marker = (word and 0x0010) != 0
            val state = word and 0x07
            absTime += deltaTicks * eventTickCycles / coreClockHz
            val dtUs = deltaTicks * eventTickCycles / coreClockHz * 1_000_000.0
            val newLevel = (state and 1) - ((state ushr 1) and 1)
            if (marker) addMarker(absTime-origin,newLevel)
            addLevel(absTime,newLevel)
            // The interval between two real gate edges applies the PREVIOUS bridge state.
            if (prevEdgeState != null && dtUs > 0.0) {
                val (fva, fvb) = fluxVoltageVector(prevEdgeState!!)
                fluxAlpha += fva * dtUs / 2500.0
                fluxBeta += fvb * dtUs / 2500.0
                if (prevEdgeT != null) fluxTraj.addLast(FluxSample(absTime, fluxAlpha, fluxBeta))
            }
            prevEdgeT = absTime
            prevEdgeState = state
            exportRows.addLast(ScopeExportRow("EVENT",absTime-origin,0,0,0,0,if(marker)1 else 0,state,streamModeCode))
        }
    }
    // Backward compatibility for legacy type-3 firmware; current DTC uses type-2 EVENT.
    private fun processDtcCompact(packet: C8Protocol.WavePacket) {
        var offset = 0
        repeat(packet.count) {
            val header = packet.payload[offset].toInt() and 0xFF
            offset++
            val deltaCode = (header ushr 3) and 0x1F
            val state = header and 0x07
            val deltaTicks8 = if (deltaCode == 31) {
                val value = (packet.payload[offset].toInt() and 0xFF) or
                    ((packet.payload[offset + 1].toInt() and 0xFF) shl 8)
                offset += 2
                value
            } else deltaCode
            absTime += deltaTicks8 * 8e-6
            val dtUs = deltaTicks8 * 8.0
            val newLevel = (state and 1) - ((state ushr 1) and 1)
            addLevel(absTime, newLevel)
            if (prevEdgeState != null && dtUs > 0.0) {
                val (fva, fvb) = fluxVoltageVector(prevEdgeState!!)
                fluxAlpha += fva * dtUs / 2500.0
                fluxBeta += fvb * dtUs / 2500.0
                if (prevEdgeT != null) fluxTraj.addLast(FluxSample(absTime, fluxAlpha, fluxBeta))
            }
            prevEdgeT = absTime
            prevEdgeState = state
            exportRows.addLast(ScopeExportRow("DTC", absTime-origin, 0, 0, 0, 0, 0, state, streamModeCode))
        }
    }

    @Synchronized fun snapshot(): ScopeSnapshot {
        val streamNow = max(0.0, absTime - origin)
        val idleS = if (active && lastPacketWallMs > 0L)
            ((wallMs() - lastPacketWallMs) / 1000.0).coerceIn(0.0, idleAdvanceMaxS)
        else 0.0
        // Keep "now" monotonic (a delayed packet must not pull the sweep back,
        // which would reset the trigger anchor) but never let it lead the
        // acquired data by more than the idle cap.
        val target = streamNow + idleS
        displayNow = max(displayNow, target).coerceAtMost(streamNow + idleAdvanceMaxS)
        return ScopeSnapshot(trace.toList(), markers.toList(), displayNow,
            when(streamModeCode) { 1 -> "实际 U/V 引脚事件"; 2 -> "逐载波 PWM 状态重建"; 3 -> "旧版 DTC 压缩门极事件"; else -> "无输出 / 0 电平" },
            active, windowMs, expectedFundamentalHz, fluxTrajectory = fluxTraj.toList(),
            droppedFrames = droppedCount, gapCount = gapCount,
            lastSampleTime = lastSampleTime)
    }

    /** U-V PWM/event trace CSV. Column layout matches the PC host's 9-column export. */
    @Synchronized fun exportCsv(): String {
        val out = StringBuilder("mode,time_from_capture_start_s,duty_u_x255,duty_v_x255,duty_w_x255,period_us,phase_marker,state_uv_bits,mode_code\n")
        exportRows.forEach { r ->
            out.append("${r.mode},${r.time},${r.dutyU},${r.dutyV},${r.dutyW},${r.periodUs},${r.marker},${r.state},${r.modeCode}\n")
        }
        return out.toString()
    }

    /**
     * Normalized flux-locus CSV, matching PC/interaction_widgets.py::export_csv.
     * The locus is a switch-vector integral with a 2500 us normalization
     * timebase; path records whether the source was PWM duty or gate edges.
     */
    @Synchronized fun exportFluxCsv(): String {
        val out = StringBuilder("time_s,psi_alpha_norm,psi_beta_norm,recon_path,normalization_timebase_us\n")
        val path = if (streamModeCode == 2) "pwm_true_duty_normalized_integral"
        else "gate_edge_normalized_integral"
        fluxTraj.forEach { s ->
            out.append("%.6f,%.6f,%.6f,%s,%.1f\n".format(Locale.US,
                s.t, s.alpha, s.beta, path, 2500.0))
        }
        return out.toString()
    }
}

class UvScopeView(context: Context) : View(context) {
    var snapshot: ScopeSnapshot = ScopeSnapshot(listOf(ScopePoint(0.0,0)), emptyList(),0.0,"无输出 / 0 电平",false,100)
        set(value) {
            // A new stream or a sequence-loss reset restarts acquisition time at zero.
            // Do not let an old trigger timestamp pin the new trace to an invalid window.
            // Only a restarted capture (time rewinds to zero) invalidates the
            // held window. Simply stopping acquisition keeps the last real
            // screen instead of sliding into an extrapolated empty window.
            if (value.now + 1e-9 < field.now) {
                triggerViewStart = null
                triggerViewLevel = 0
            }
            field = value
            invalidate()
        }
    private val p = Paint(Paint.ANTI_ALIAS_FLAG)
    private var triggerViewStart: Double? = null
    private var triggerViewLevel = 0
    var expectedFundamentalHz: Double = 0.0
        set(value) { field = if (value.isFinite() && value > 0.0) value else 0.0; invalidate() }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas); canvas.drawColor(Color.WHITE)
        val snap = snapshot; val w = width.toFloat(); val h = height.toFloat()
        val left = 76f; val right = w - 22f; val top = 30f; val bottom = h - 45f
        if (right <= left || bottom <= top) return
        val windowS = max(.001, snap.windowMs/1000.0)
        val markers = snap.markers
        val now = snap.now
        // A real U-V crossing never "expires". Take the newest complete marker
        // and never jump back to an older one; new markers keep refreshing the
        // locked window, so irregular DTC streams cannot pin the screen.
        if (snap.active && markers.isNotEmpty()) {
            val chosen = chooseScopeTrigger(markers, now, windowS, triggerViewStart)
            if (chosen != null) { triggerViewStart = chosen.time; triggerViewLevel = chosen.level }
        }
        val anchor = triggerViewStart
        // Hold the locked window on a stalled stream and never draw beyond the
        // newest real sample (see [scopeViewWindow]). The old free-running
        // fallback stretched the final level into a fabricated long pulse.
        val (viewStart, dataEnd) = scopeViewWindow(anchor, snap.active, now, windowS,
            snap.lastSampleTime, markers.isNotEmpty())
        val viewEnd = viewStart + windowS
        val yHigh = top + (bottom-top)*.12f; val yMid=(top+bottom)/2f; val yLow=bottom-(bottom-top)*.12f
        for (i in 0..10) {
            val x=left+(right-left)*i/10f
            p.color=Color.rgb(225,229,233);p.strokeWidth=1f;canvas.drawLine(x,top,x,bottom,p)
            p.color=Color.DKGRAY;p.textSize=10f;p.textAlign=Paint.Align.CENTER
            canvas.drawText("%.3g".format(windowS*1000*i/10),x,bottom+15,p)
        }
        val levels=listOf(yHigh to "+1 (+Vdc)",yMid to "0",yLow to "-1 (-Vdc)")
        levels.forEach { (y,label) ->
            p.color=if(label=="0") Color.LTGRAY else Color.rgb(220,225,230)
            p.pathEffect=if(label=="0") null else android.graphics.DashPathEffect(floatArrayOf(4f,4f),0f)
            canvas.drawLine(left,y,right,y,p);p.pathEffect=null
            p.color=Color.DKGRAY;p.textSize=10f;p.textAlign=Paint.Align.RIGHT
            canvas.drawText(label,left-7,y+3,p)
        }
        fun xFor(t:Double)=left+(right-left)*((t-viewStart)/windowS).coerceIn(0.0,1.0).toFloat()
        fun yFor(l:Int)=if(l>0)yHigh else if(l<0)yLow else yMid
        val trace=snap.points
        val gapXs = mutableListOf<Float>()
        run {
            var level=0;var known=false
            trace.forEach { point ->
                if (point.level != SCOPE_GAP_LEVEL && point.time<=viewStart+1e-12) {
                    level=point.level;known=true
                }
            }
            if(!known && anchor != null) level=triggerViewLevel
            val path=Path();path.moveTo(left,yFor(level))
            var gapPending=false
            trace.forEach { point ->
                if(point.time>viewStart+1e-12 && point.time<=dataEnd+1e-9){
                    val x=xFor(point.time)
                    when {
                        point.level == SCOPE_GAP_LEVEL -> {
                            // End the current run at the last real level and
                            // break the path: never join across lost frames.
                            path.lineTo(x,yFor(level))
                            gapXs.add(x)
                            gapPending=true
                        }
                        gapPending -> {
                            path.moveTo(x,yFor(point.level))
                            gapPending=false
                            level=point.level
                        }
                        else -> {
                            path.lineTo(x,yFor(level));path.lineTo(x,yFor(point.level));level=point.level
                        }
                    }
                }
            }
            if(!gapPending) path.lineTo(xFor(dataEnd),yFor(level))
            p.color=Color.rgb(13,120,149);p.style=Paint.Style.STROKE;p.strokeWidth=1.7f;p.strokeCap=Paint.Cap.ROUND
            canvas.drawPath(path,p);p.style=Paint.Style.FILL
        }
        // Explicit gap / no-data markers instead of a synthetic long pulse.
        if (gapXs.isNotEmpty()) {
            p.color=Color.rgb(214,118,32);p.strokeWidth=1.4f;p.style=Paint.Style.STROKE
            p.pathEffect=android.graphics.DashPathEffect(floatArrayOf(3f,3f),0f)
            gapXs.forEach { x -> canvas.drawLine(x,top,x,bottom,p) }
            p.pathEffect=null
        }
        if (dataEnd + 1e-6 < viewEnd) {
            val gx=xFor(dataEnd)
            p.color=Color.rgb(214,118,32);p.strokeWidth=1.2f;p.style=Paint.Style.STROKE
            p.pathEffect=android.graphics.DashPathEffect(floatArrayOf(3f,4f),0f)
            canvas.drawLine(gx,top,gx,bottom,p);p.pathEffect=null
            p.color=Color.GRAY;p.textSize=9f;p.textAlign=Paint.Align.CENTER;p.style=Paint.Style.FILL
            canvas.drawText("等待采样", (gx+right)/2f, top+12f, p)
        }
        p.color=Color.rgb(13,120,149);p.pathEffect=android.graphics.DashPathEffect(floatArrayOf(4f,3f),0f)
        canvas.drawLine(left,top,left,bottom,p);p.pathEffect=null
    }
}

/**
 * Renders the reconstructed normalized flux-linkage locus in the alpha-beta plane.
 * The locus is dimensionless (unit switch-vector integrated over 2500 us per
 * normalized unit) and is auto-scaled to the current orbit so it stays visible
 * across operating points. A faint reference grid (0.5 / 1.0 / 1.5 ... normalized
 * radii) and the alpha/beta axes are drawn; the live tip is marked with a dot.
 */
class FluxTrajectoryView(context: Context) : View(context) {
    var fluxSamples: List<FluxSample> = emptyList()
        set(value) { field = value; invalidate() }
    private val p = Paint(Paint.ANTI_ALIAS_FLAG)
    private val traceColor = Color.rgb(198, 64, 12)
    // The reconstruction origin (0,0) is kept FIXED at the view center so any real
    // DC offset of the reconstructed flux is shown truthfully. Only the SCALE is
    // low-pass smoothed, so the locus does not breathe as the capture window slides.
    private var viewScale = 1.0
    private var viewCx = 0.0
    private var viewCy = 0.0
    private var viewInit = false
    // Once the orbit centre has settled we LOCK it, so packet loss / window
    // sliding no longer drags the locus around (that was the "origin jump").
    private var fluxLocked = false
    private var fluxStableFrames = 0
    private var prevLastT = 0.0

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        canvas.drawColor(Color.WHITE)
        val w = width.toFloat(); val h = height.toFloat()
        val padL = 40f; val padR = 14f; val padT = 26f; val padB = 30f
        val left = padL; val right = w - padR; val top = padT; val bottom = h - padB
        if (right <= left || bottom <= top) return
        val cx = (left + right) / 2f; val cy = (top + bottom) / 2f
        val r = min(right - left, bottom - top) / 2f * 0.86f

        val samples = fluxSamples
        if (samples.size < 2) {
            viewInit = false; fluxLocked = false; fluxStableFrames = 0; prevLastT = 0.0
            p.color = Color.GRAY; p.textSize = 13f; p.textAlign = Paint.Align.CENTER
            canvas.drawText("等待遥测数据；连接控制器并启动波形采集", cx, cy, p)
            p.color = Color.DKGRAY; p.textAlign = Paint.Align.LEFT; p.textSize = 11f
            p.typeface = android.graphics.Typeface.DEFAULT_BOLD
            canvas.drawText("归一化磁链轨迹（α-β 平面）", left, top - 10f, p)
            p.typeface = android.graphics.Typeface.DEFAULT
            p.textSize = 10f; p.color = Color.GRAY; p.textAlign = Paint.Align.RIGHT
            canvas.drawText("点数 0", right, top - 10f, p)
            return
        }

        // --- Stable, origin-centred locus -----------------------------------
        // The reconstructed flux integrates the applied switch vector from zero at
        // acquisition reset, so the orbit carries a CONSTANT DC offset
        // (= -true initial flux). We centre the orbit on its own centroid so it
        // sits at the view origin, then LOCK that centre once it has settled.
        // Locking (instead of re-tracking the sliding window every frame) is what
        // stops the locus from jumping when packets are lost or the 3 s capture
        // window slides and prunes old points. The true reconstruction origin
        // (psi = 0) is still marked, so the DC offset stays visible. After the
        // lock only the SCALE stays adaptive, keeping the whole orbit in view
        // without breathing.
        val lastT = samples.last().t
        if (lastT < prevLastT - 0.25) { viewInit = false; fluxLocked = false; fluxStableFrames = 0 }
        prevLastT = lastT

        var sx = 0.0; var sy = 0.0
        for (s in samples) { sx += s.alpha; sy += s.beta }
        val mx = sx / samples.size
        val my = sy / samples.size
        var maxR = 0.05
        for (s in samples) {
            val dx = s.alpha - mx; val dy = s.beta - my
            val m = Math.hypot(dx, dy)
            if (m > maxR) maxR = m
        }
        val targetScale = r / (maxR * 1.15)
        if (!viewInit) {
            viewCx = mx; viewCy = my; viewScale = targetScale; viewInit = true; fluxLocked = false; fluxStableFrames = 0
        } else if (!fluxLocked) {
            viewCx += (mx - viewCx) * 0.08
            viewCy += (my - viewCy) * 0.08
            viewScale += (targetScale - viewScale) * 0.08
            // The centroid of a closed orbit is constant; once it has stopped
            // moving frame-to-frame we freeze it. A partial arc (very low speed)
            // keeps moving, so we wait until a full revolution has accumulated.
            val dc = Math.hypot(mx - viewCx, my - viewCy)
            if (dc < 1e-3) fluxStableFrames++ else fluxStableFrames = 0
            if (fluxStableFrames >= 15 || samples.size >= 8000) fluxLocked = true
        } else {
            // Centre locked: only the scale adapts so the orbit stays in view.
            viewScale += (targetScale - viewScale) * 0.05
        }

        // Reference rings centered on the (fixed) origin.
        p.style = Paint.Style.STROKE; p.strokeWidth = 1f
        var ring = 0.5
        while (ring * viewScale <= r) {
            p.color = Color.rgb(228, 232, 236)
            canvas.drawCircle(cx, cy, (ring * viewScale).toFloat(), p)
            p.color = Color.GRAY; p.textSize = 9f; p.textAlign = Paint.Align.LEFT
            canvas.drawText("%.1f".format(ring), cx + (ring * viewScale).toFloat() + 2f, cy - 3f, p)
            ring += 0.5
        }
        // Axes through the (fixed) origin.
        p.color = Color.rgb(210, 214, 218); p.strokeWidth = 1f
        canvas.drawLine(left, cy, right, cy, p)
        canvas.drawLine(cx, top, cx, bottom, p)
        // Mark the true reconstruction origin (psi = 0); with the orbit centred,
        // this sits off the centre by the constant DC offset, keeping it visible.
        val ox = (cx - viewCx * viewScale).toFloat()
        val oy = (cy + viewCy * viewScale).toFloat()
        p.color = Color.rgb(120, 120, 120); p.strokeWidth = 1.2f
        canvas.drawLine(ox - 4f, oy, ox + 4f, oy, p)
        canvas.drawLine(ox, oy - 4f, ox, oy + 4f, p)
        p.color = Color.GRAY; p.textSize = 9f; p.textAlign = Paint.Align.LEFT
        canvas.drawText("ψ=0", ox + 5f, oy - 5f, p)
        p.color = Color.DKGRAY; p.textSize = 10f
        p.textAlign = Paint.Align.RIGHT; canvas.drawText("α →", right, cy - 4f, p)
        p.textAlign = Paint.Align.LEFT; canvas.drawText("β ↑", cx + 4f, top + 10f, p)

        // Title + live point count.
        p.color = Color.DKGRAY; p.textAlign = Paint.Align.LEFT; p.textSize = 11f
        p.typeface = android.graphics.Typeface.DEFAULT_BOLD
        canvas.drawText("归一化磁链轨迹（α-β 平面）", left, top - 10f, p)
        p.typeface = android.graphics.Typeface.DEFAULT
        p.textSize = 10f; p.color = Color.GRAY; p.textAlign = Paint.Align.RIGHT
        canvas.drawText("点数 ${samples.size}", right, top - 10f, p)

        // Shape-preserving decimation (turns + >=0.7px spacing). Origin not shifted.
        val path = Path()
        var prevA = 0.0; var prevB = 0.0
        var prevDa = 0.0; var prevDb = 0.0; var prevDaInit = false
        var lastPx: Float? = null; var lastPy: Float? = null
        val n = samples.size
        var started = false
        for (i in 0 until n) {
            val a = samples[i].alpha - viewCx; val b = samples[i].beta - viewCy
            val x = (cx + a * viewScale).toFloat()
            val y = (cy - b * viewScale).toFloat()
            var turn: Boolean
            if (!prevDaInit) { turn = true; prevDa = 0.0; prevDb = 0.0; prevDaInit = true }
            else {
                val da = a - prevA; val db = b - prevB
                val cross = prevDa * db - prevDb * da
                val sc = (Math.abs(prevDa) + Math.abs(prevDb)) * (Math.abs(da) + Math.abs(db))
                turn = sc > 0.0 && Math.abs(cross) > 1e-4 * sc
                prevDa = da; prevDb = db
            }
            val far = (lastPx == null) || (Math.abs(x - lastPx!!) >= 0.7f) || (Math.abs(y - lastPy!!) >= 0.7f)
            if (turn || far || i == n - 1) {
                if (!started) { path.moveTo(x, y); started = true } else path.lineTo(x, y)
                lastPx = x; lastPy = y
            }
            prevA = a; prevB = b
        }
        p.color = traceColor; p.style = Paint.Style.STROKE; p.strokeWidth = 1.6f; p.strokeCap = Paint.Cap.ROUND
        canvas.drawPath(path, p); p.style = Paint.Style.FILL
        // Live tip.
        val last = samples.last()
        val lx = (cx + (last.alpha - viewCx) * viewScale).toFloat()
        val ly = (cy - (last.beta - viewCy) * viewScale).toFloat()
        p.color = Color.rgb(220, 38, 38); canvas.drawCircle(lx, ly, 3f, p)
    }
}

