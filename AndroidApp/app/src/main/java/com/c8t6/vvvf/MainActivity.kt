package com.c8t6.vvvf

import android.Manifest
import android.app.Activity
import android.app.PendingIntent
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothSocket
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.pm.PackageManager
import android.graphics.Typeface
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbManager
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import android.text.Editable
import android.text.InputType
import android.text.TextWatcher
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.widget.ArrayAdapter
import android.widget.Button
import android.widget.CheckBox
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.HorizontalScrollView
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.SeekBar
import android.widget.Spinner
import android.widget.TextView
import android.widget.Toast
import org.json.JSONArray
import org.json.JSONObject
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import com.hoho.android.usbserial.util.SerialInputOutputManager
import java.io.IOException
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.Socket
import java.nio.charset.StandardCharsets
import java.util.ArrayDeque
import java.util.Locale
import java.util.UUID
import java.util.concurrent.LinkedBlockingQueue
import kotlin.concurrent.thread
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.roundToInt

/**
 * Full Android port of the PC upper computer. The UART text/binary protocol is shared;
 * no simplified substitute protocol or synthetic waveform data is used.
 */
class MainActivity : Activity() {
    private val mainHandler = Handler(Looper.getMainLooper())
    private val sppUuid = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB")
    private val permissionRequest = 4101
    private val bluetoothEnableRequest = 4102
    private val createFileRequest = 4103
    private val bluetoothAdapter: BluetoothAdapter? by lazy { (getSystemService(BLUETOOTH_SERVICE) as BluetoothManager).adapter }
    private val usbManager: UsbManager by lazy { getSystemService(Context.USB_SERVICE) as UsbManager }
    private val pairedDevices = mutableListOf<BluetoothDevice>()
    private var socket: BluetoothSocket? = null
    private var usbPort: UsbSerialPort? = null
    private var usbConnection: UsbDeviceConnection? = null
    private var activeUsbDevice: UsbDevice? = null
    private var usbIoManager: SerialInputOutputManager? = null
    private var usbReceiverRegistered = false
    private val usbPermissionAction by lazy { "$packageName.C8T6_USB_PERMISSION" }
    @Volatile private var readerRunning = false
    @Volatile private var helloReady = false
    @Volatile private var connected = false
    @Volatile private var activeTransport: String? = null
    @Volatile private var parameterIoActive = false
    @Volatile private var statePollGeneration = 0
    private var rememberedBluetoothDevice: BluetoothDevice? = null
    private var rememberedBluetoothBaud = 115200
    // 第二上位机：经 PC 的 TCP 桥接共用同一路串口，不再抢占 COM 口。
    private var bridgeSocket: Socket? = null
    private var bridgeOutput: java.io.OutputStream? = null
    // 反向桥接：本机持有串口，PC 作为 TCP 客户端接入并共享参数。
    private var reverseBridge: ReverseBridgeServer? = null
    private val reverseBridgePort = 1349
    @Volatile private var suppressAutoReconnect = false
    @Volatile private var activityClosing = false
    private var reconnectTask: Runnable? = null
    private val writeLock = Any()
    private val requestLock = Any()
    private val responseLines = LinkedBlockingQueue<String>(8192)
    private val decoder = C8Protocol.StreamDecoder()
    private val scopeAcquisition = ScopeAcquisition()
    private val telemetryLock = Any()
    private val telemetrySamples = ArrayDeque<TelemetrySample>()
    private val logLines = ArrayDeque<String>()
    private var udpSocket: DatagramSocket? = null
    private var udpEnabled = false
    private var pendingDocument: Pair<String, String>? = null
    private var chmBanks: List<ChmBank> = emptyList()

    private lateinit var root: LinearLayout
    private lateinit var pageHost: FrameLayout
    private lateinit var statusText: TextView
    private lateinit var detailText: TextView
    private lateinit var deviceSpinner: Spinner
    private lateinit var baudSpinner: Spinner
    private lateinit var connectButton: Button
    private var logText: TextView? = null
    private val navButtons = mutableListOf<TextView>()
    private var connectionPanel: LinearLayout? = null
    private var connectionDot: TextView? = null
    private var paramsHost: FrameLayout? = null
    private val paramsChips = mutableListOf<TextView>()
    private var paramsTabIndex = 0
    private var activePage = 0
    private var directionLever: DirectionLeverView? = null
    private var driveNotchText: TextView? = null
    private var driveNotchZoneText: TextView? = null
    private var driveFrequencyText: TextView? = null
    private var driveStrategyText: TextView? = null
    private var driveVoltageText: TextView? = null
    private var driveElectricalText: TextView? = null
    private var scopeView: UvScopeView? = null
    private var driveScopeView: UvScopeView? = null
    private var currentView: CurrentWaveformView? = null
    private var speedometerView: SpeedometerView? = null
    private var fluxTrajectoryView: FluxTrajectoryView? = null
    private var scopeFrequencyText: TextView? = null
    private var scopeStrategyText: TextView? = null
    private var scopeVoltageText: TextView? = null
    private var scopeStatusText: TextView? = null
    private var strategyCurveView: StrategyCurveView? = null
    private var strategyCarrierCurveView: StrategyCurveView? = null
    private var tractionLever: TractionLeverView? = null
    private var gainLever: GainLeverView? = null
    private var gainValueText: TextView? = null

    private var currentFrequencyHz = 0.0
    private var currentDirection = 0
    private var currentGain = 1.0
    private var currentNotch = 10
    private var currentModeId = 0
    private var currentWaveformId = 0
    private var currentVoltage = 0.0
    private var currentSpeedKmh = 0.0
    private var latestTelemetry: TelemetrySample? = null
    private var gainSeekBar: SeekBar? = null
    private var gainValueEdit: EditText? = null
    // Real-time GAIN: UI events are debounced, and the sender coalesces to the
    // newest value so a fast drag never queues hundreds of UART round trips.
    private var updatingGainUi = false
    private var pendingGainRaw: Int? = null
    private val gainApplyRunnable = Runnable { pendingGainRaw?.let { requestGainRaw(it) } }
    private val gainIoLock = Any()
    private var gainIoPending: Int? = null
    private var gainIoActive = false
    private var lastAppliedGainRaw: Int? = null
    private var frequencyValueEdit: EditText? = null
    private var telemetryEnabled = false
    private var captureEnabled = false
    /** User intent, kept across a dropped link so the stream can be re-armed on reconnect. */
    private var captureDesired = false
    private var sameAccelDecel = true
    // 策略只从单片机读取，不再用本地默认表；连接前为空并显示未同步提示。
    private var accelSegments = mutableListOf<StrategySegment>()
    private var decelSegments = mutableListOf<StrategySegment>()
    private var activeEditorGroup = "A"
    private var updatingStrategyUi = false

    private val notchLabels = listOf("紧急制动", "B8", "B7", "B6", "B5", "B4", "B3", "B2", "B1", "滑行", "惰行", "P1", "P2", "P3", "P4", "P5")
    private val defaultNotchRates = doubleArrayOf(-100.0, -8.0, -7.0, -6.0, -5.0, -4.0, -3.0, -2.0, -1.0, 0.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0)
    private val notchRateEdits = mutableListOf<EditText>()
    private val notchAccelEdits = mutableListOf<EditText>()
    private val speedFields = mutableMapOf<String, EditText>()
    private val globalFields = mutableMapOf<String, EditText>()
    private val strategyFormsA = mutableListOf<SegmentForm>()
    private val strategyFormsD = mutableListOf<SegmentForm>()
    private var strategySameCheck: CheckBox? = null
    private var strategyEditorContainer: LinearLayout? = null
    private var strategyGroupSpinner: Spinner? = null

    private val usbPermissionReceiver = object : BroadcastReceiver() {
        override fun onReceive(context: Context, intent: Intent) {
            if (intent.action != usbPermissionAction) return
            val granted = intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)
            val device = usbDeviceFromIntent(intent)
            if (granted && device != null) openUsbDevice(device, selectedBaud())
            else toast("USB 串口权限未授予")
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        // 本地 poly_model 只有 4 个查表策略；CP/EP 由固件实时计算，补进目录
        // 才能在离线状态下出现在两级选择器里。
        chmBanks = withComputedBanks(runCatching { PolyModelCatalog.load(this) }.getOrDefault(emptyList()))
        currentNotch = preferences().getInt("notch", 10).coerceIn(0, 15)
        currentGain = preferences().getFloat("gain", 1.0f).toDouble().coerceIn(0.0, 2.0)
        // 不再加载内置默认策略或本地缓存；握手成功后由 readStrategiesFromFirmware() 读取。
        registerUsbReceiver()
        buildRootUi()
        refreshCurrentChart()
        refreshPairedDevicesWithPermission()
        appendLog("Android 上位机已启动；本地 poly_model 模型数量：${chmBanks.size}")
    }

    // ---------------------------------------------------------------------
    // Root layout and navigation
    // ---------------------------------------------------------------------
    private fun buildRootUi() {
        root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setBackgroundColor(Palette.page)
        }
        setContentView(root)

        // Target SDK 35 runs edge-to-edge: pad the root with the system bar
        // and cutout insets so the title bar sits below the status bar.
        root.setOnApplyWindowInsetsListener { view, insets ->
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                val bars = insets.getInsets(
                    android.view.WindowInsets.Type.systemBars() or
                        android.view.WindowInsets.Type.displayCutout())
                view.setPadding(bars.left, bars.top, bars.right, bars.bottom)
                android.view.WindowInsets.CONSUMED
            } else {
                @Suppress("DEPRECATION")
                view.setPadding(
                    insets.systemWindowInsetLeft, insets.systemWindowInsetTop,
                    insets.systemWindowInsetRight, insets.systemWindowInsetBottom)
                @Suppress("DEPRECATION")
                insets.consumeSystemWindowInsets()
            }
        }

        // ------------------------------------------------------------------
        // Persistent title bar: as in the desktop program the link state is
        // always on screen, while the serial controls live in a sheet instead
        // of eating a whole tab.
        // ------------------------------------------------------------------
        val bar = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setBackgroundColor(Palette.card)
            setPadding(dp(14), dp(8), dp(8), dp(8))
        }
        val titles = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        titles.addView(TextView(this).apply {
            text = "C8T6 VVVF 上位机"
            textSize = 17f
            typeface = Typeface.DEFAULT_BOLD
            setTextColor(Palette.title)
        })
        val statusRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL }
        connectionDot = TextView(this).apply {
            text = "●"
            textSize = 10f
            setTextColor(0xFF9AA5B1.toInt())
            setPadding(0, 0, dp(4), 0)
        }
        statusRow.addView(connectionDot)
        statusText = TextView(this).apply {
            text = "未连接 · CH340 USB-OTG 或蓝牙 SPP"
            textSize = 11.5f
            setTextColor(Palette.subtitle)
            maxLines = 1
            ellipsize = android.text.TextUtils.TruncateAt.END
        }
        statusRow.addView(statusText, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
        titles.addView(statusRow)
        bar.addView(titles, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))

        connectButton = button("连接") { toggleBluetoothConnection() }.apply {
            textSize = 12f
            setPadding(dp(2), 0, dp(2), 0)
        }
        bar.addView(connectButton, LinearLayout.LayoutParams(dp(84), dp(40)))
        bar.addView(button("串口…") { showConnectionSheet() }.apply {
            textSize = 12f
            setPadding(dp(2), 0, dp(2), 0)
        }, LinearLayout.LayoutParams(dp(64), dp(40)).apply { leftMargin = dp(6) })
        root.addView(bar, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT))

        pageHost = FrameLayout(this)
        root.addView(pageHost, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f))

        // ------------------------------------------------------------------
        // Bottom tab strip: the five top-level areas of the desktop program,
        // reachable with one thumb.
        // ------------------------------------------------------------------
        val nav = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            setBackgroundColor(Palette.card)
            setPadding(dp(6), dp(5), dp(6), dp(6))
        }
        navButtons.clear()
        listOf("驾驶", "波形", "电流", "策略", "参数").forEachIndexed { index, title ->
            val tab = TextView(this).apply {
                text = title
                textSize = 13f
                gravity = Gravity.CENTER
                setOnClickListener { showPage(index) }
            }
            navButtons += tab
            nav.addView(tab, LinearLayout.LayoutParams(0, dp(44), 1f).apply { setMargins(dp(2), 0, dp(2), 0) })
        }
        root.addView(nav, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT))

        connectionPanel = buildConnectionPanel()
        showPage(0)
    }

    /** Serial sheet, built once so the spinners keep their selection across opens. */
    private fun buildConnectionPanel(): LinearLayout {
        val panel = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(18), dp(6), dp(18), dp(6))
        }
        panel.addView(label("蓝牙 SPP 需先在系统设置中与 JDY-31 / HC-05 配对；CH340 用 OTG 线接入。", 12f), matchWrap())
        val row = hrow()
        deviceSpinner = spinner(emptyList())
        row.addView(deviceSpinner, LinearLayout.LayoutParams(0, dp(46), 1.35f))
        val rememberedBaud = if (preferences().getBoolean("remember_baud", true)) preferences().getInt("baud", 115200) else 115200
        baudSpinner = spinner(C8Protocol.BAUD_RATES.map { it.toString() }).apply {
            setSelection(C8Protocol.BAUD_RATES.indexOf(rememberedBaud).coerceAtLeast(0))
        }
        row.addView(baudSpinner, LinearLayout.LayoutParams(0, dp(46), 1f))
        panel.addView(row, matchWrap())
        val row2 = hrow()
        row2.addView(button("刷新设备") { refreshPairedDevicesWithPermission() }, LinearLayout.LayoutParams(0, dp(46), 1f))
        row2.addView(button("连接 / 断开蓝牙") { toggleBluetoothConnection() }, LinearLayout.LayoutParams(0, dp(46), 1.4f))
        panel.addView(row2, matchWrap())
        panel.addView(button("连接 CH340 / USB-OTG") { connectUsb() }, matchWrap())
        panel.addView(label("策略的读取与提交在「策略」页；参数提交时输出会短暂停止，完成后恢复原频率。", 11.5f), matchWrap())
        return panel
    }

    private fun showConnectionSheet() {
        val panel = connectionPanel ?: return
        (panel.parent as? ViewGroup)?.removeView(panel)
        val dialog = android.app.AlertDialog.Builder(this)
            .setTitle("串口连接")
            .setView(ScrollView(this).apply { addView(panel) })
            .setNegativeButton("关闭", null)
            .create()
        dialog.setOnDismissListener { (panel.parent as? ViewGroup)?.removeView(panel) }
        dialog.show()
    }

    private fun showPage(index: Int) {
        activePage = index
        pageHost.removeAllViews()
        scopeView = null; driveScopeView = null; currentView = null; speedometerView = null; fluxTrajectoryView = null
        scopeFrequencyText = null; scopeStrategyText = null; scopeVoltageText = null
        scopeStatusText = null
        tractionLever = null; directionLever = null; paramsHost = null
        gainLever = null; gainValueText = null; strategyCarrierCurveView = null
        driveNotchText = null; driveNotchZoneText = null
        driveFrequencyText = null; driveStrategyText = null; driveVoltageText = null; driveElectricalText = null
        val page = when (index) {
            0 -> buildDrivePage()
            1 -> buildScopePage()
            2 -> buildCurrentPage()
            3 -> buildStrategyPage()
            else -> buildParamsPage()
        }
        navButtons.forEachIndexed { i, tab ->
            val selected = i == index
            tab.background = tabBackground(selected)
            tab.setTextColor(if (selected) Palette.heading else Palette.subtitle)
            tab.typeface = if (selected) Typeface.DEFAULT_BOLD else Typeface.DEFAULT
        }
        // Every page now scrolls: the handles keep their vertical drags by
        // claiming the touch stream on ACTION_DOWN (see CabViews.kt).
        val host: View = ScrollView(this).apply {
            isFillViewport = true
            setBackgroundColor(Palette.page)
            addView(page)
        }
        pageHost.addView(host)
    }

    private fun tabBackground(selected: Boolean): android.graphics.drawable.GradientDrawable =
        android.graphics.drawable.GradientDrawable().apply {
            cornerRadius = dp(9).toFloat()
            setColor(if (selected) Palette.navActive else 0x00000000)
        }

    /**
     * Cab page, laid out like the reference mobile dashboard: a gauge card
     * (speedometer + fundamental frequency + modulation summary), then the
     * live line-voltage waveform, the traction / direction handles with
     * one-notch stepping, the modulation-ratio multiplier (GAIN) handle and
     * the band program summary. Deliberately no inverter switch and no
     * acceleration-rate setting here.
     */
    private fun buildDrivePage(): View {
        val page = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(10), dp(8), dp(10), dp(10))
        }

        // -- 1. Gauge card: speedometer left, big frequency + strategy right --
        val gaugeCard = card().apply { setPadding(dp(12), dp(12), dp(12), dp(12)) }
        val gaugeRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        val gauge = SpeedometerView(this).apply { speedKmh = currentSpeedKmh }
        speedometerView = gauge
        gaugeRow.addView(gauge, LinearLayout.LayoutParams(0, dp(170), 1.0f))
        val info = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(14), 0, dp(2), 0)
        }
        driveFrequencyText = TextView(this).apply {
            text = "%.2f Hz".format(Locale.US, currentFrequencyHz)
            textSize = 30f
            typeface = Typeface.DEFAULT_BOLD
            setTextColor(0xFF1565C0.toInt())
        }
        info.addView(driveFrequencyText)
        driveStrategyText = TextView(this).apply {
            textSize = 15f
            typeface = Typeface.DEFAULT_BOLD
            setTextColor(Palette.heading)
            setPadding(0, dp(8), 0, 0)
        }
        info.addView(driveStrategyText)
        driveVoltageText = TextView(this).apply {
            textSize = 12.5f
            setTextColor(Palette.subtitle)
            setPadding(0, dp(4), 0, 0)
        }
        info.addView(driveVoltageText)
        driveElectricalText = TextView(this).apply {
            textSize = 11f
            setTextColor(Palette.subtitle)
            setPadding(0, dp(8), 0, 0)
            maxLines = 4
        }
        info.addView(driveElectricalText)
        gaugeRow.addView(info, LinearLayout.LayoutParams(
            0, LinearLayout.LayoutParams.WRAP_CONTENT, 1.05f))
        gaugeCard.addView(gaugeRow, matchWrap())
        page.addView(gaugeCard, matchWrap())

        // -- 2. Live waveform card (same stream as the 波形 tab) --
        val waveCard = card().apply { setPadding(dp(8), dp(8), dp(8), dp(8)) }
        val driveScope = UvScopeView(this).apply {
            expectedFundamentalHz = currentFrequencyHz
            snapshot = scopeAcquisition.snapshot()
        }
        driveScopeView = driveScope
        // Compress the live waveform vertically so the flux trajectory fits below it.
        waveCard.addView(driveScope, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT, dp(108)))
        // Flux-linkage trajectory occupies the space freed by compressing the waveform.
        val driveFlux = FluxTrajectoryView(this)
        fluxTrajectoryView = driveFlux
        waveCard.addView(driveFlux, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT, dp(150)).apply { topMargin = dp(4) })
        val waveButtons = hrow()
        waveButtons.addView(button("开始采集") {
            startScope(preferences().getInt("wave_window_ms", 100))
        }, weighted())
        waveButtons.addView(button("停止采集") { stopScope() }, weighted())
        waveButtons.addView(button("波形页…") { showPage(1) }, weighted())
        waveCard.addView(waveButtons, matchWrap())
        page.addView(waveCard, matchWrap().apply { topMargin = dp(8) })

        // -- 3. Handles: traction notch left, direction right --
        val cab = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        val leverCard = card().apply { setPadding(dp(2), dp(4), dp(2), dp(4)) }
        val lever = TractionLeverView(this) { notch -> applyNotch(notch) }
        lever.selectedNotch = currentNotch
        tractionLever = lever
        leverCard.addView(lever, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.MATCH_PARENT))
        cab.addView(leverCard, LinearLayout.LayoutParams(0, dp(330), 1f))

        val dirCard = card().apply { setPadding(dp(8), dp(4), dp(8), dp(4)) }
        dirCard.addView(label("方向 · 仅 0 Hz 可切换", 10.5f, true), matchWrap())
        val dirLever = DirectionLeverView(this) { value -> changeDirection(value) }
        dirLever.direction = currentDirection
        directionLever = dirLever
        dirCard.addView(dirLever, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f))
        cab.addView(dirCard, LinearLayout.LayoutParams(0, dp(330), 1f)
            .apply { leftMargin = dp(8) })
        page.addView(cab, matchWrap().apply { topMargin = dp(8) })

        // One-notch stepping, so a precise move never depends on finger accuracy.
        val step = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setBackgroundColor(Palette.card)
            setPadding(dp(4), dp(3), dp(4), dp(3))
        }
        step.addView(button("\u25B2") { applyNotch(currentNotch - 1) }.apply { textSize = 20f },
            LinearLayout.LayoutParams(0, dp(52), 0.8f))
        val notchBox = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; gravity = Gravity.CENTER }
        driveNotchText = TextView(this).apply {
            text = "$currentNotch ${notchLabels[currentNotch]}"
            textSize = 17f
            typeface = Typeface.DEFAULT_BOLD
            setTextColor(Palette.heading)
            gravity = Gravity.CENTER
            maxLines = 1
        }
        driveNotchZoneText = TextView(this).apply {
            text = notchZoneText(currentNotch)
            textSize = 10.5f
            setTextColor(Palette.subtitle)
            gravity = Gravity.CENTER
        }
        notchBox.addView(driveNotchText)
        notchBox.addView(driveNotchZoneText)
        step.addView(notchBox, LinearLayout.LayoutParams(0, dp(52), 1.7f))
        step.addView(button("\u25BC") { applyNotch(currentNotch + 1) }.apply { textSize = 20f },
            LinearLayout.LayoutParams(0, dp(52), 0.8f))
        page.addView(step, matchWrap().apply { topMargin = dp(8) })

        // -- 4. Modulation-ratio multiplier (GAIN) handle --
        val gainCard = card().apply { setPadding(dp(14), dp(8), dp(14), dp(10)) }
        val gainHead = hrow()
        gainHead.addView(label("调制比倍率 GAIN", 13.5f, true),
            LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
        gainValueText = TextView(this).apply {
            text = "%.2f".format(Locale.US, currentGain)
            textSize = 17f
            typeface = Typeface.DEFAULT_BOLD
            setTextColor(0xFF1565C0.toInt())
        }
        gainHead.addView(gainValueText)
        gainCard.addView(gainHead, matchWrap())
        val gainLeverView = GainLeverView(this) { value -> applyGainFromLever(value) }
        gainLeverView.onPreview = { value -> scheduleGain(value, 120L) }
        gainLeverView.gain = currentGain
        gainLever = gainLeverView
        gainCard.addView(gainLeverView, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT, dp(70)))
        page.addView(gainCard, matchWrap().apply { topMargin = dp(8) })

        // -- 5. Band program summary (read-only mirror of the strategy editor) --
        val bandCard = card().apply { setPadding(dp(14), dp(8), dp(14), dp(10)) }
        bandCard.addView(label("频段程序", 14f, true), matchWrap())
        accelSegments.forEach { segment ->
            val bankSuffix = if (segment.mode == "CHM" && segment.bankId != 65535) " ${segment.bankId}" else ""
            bandCard.addView(TextView(this).apply {
                text = "%s%s ｜ %.0f ~ %.0f Hz%s%s".format(
                    Locale.US, modeDisplayName(segment.mode, segment), bankSuffix,
                    segment.frequencyStartHz, segment.frequencyEndHz,
                    bandCarrierText(segment, chmBanks),
                    if (segment.ratioMode == "AUTO") "" else " ｜ m=%.2f".format(Locale.US, segment.ratioFixed))
                textSize = 12.5f
                setTextColor(Palette.body)
                setPadding(dp(2), dp(3), dp(2), dp(3))
            }, matchWrap())
        }
        page.addView(bandCard, matchWrap().apply { topMargin = dp(8) })

        // -- 6. Direct frequency entry and stop --
        val run = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL }
        val frequency = edit("基波频率 Hz（0～20000）", "%.1f".format(Locale.US, currentFrequencyHz),
            InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL)
        frequencyValueEdit = frequency
        run.addView(frequency, LinearLayout.LayoutParams(0, dp(50), 1.1f))
        run.addView(button("设定频率") { setFrequency(frequency) }, LinearLayout.LayoutParams(0, dp(50), 1f))
        run.addView(button("停止输出") {
            runIo {
                commandOk("STOP", "OK,STOP")
                currentFrequencyHz = 0.0
                mainHandler.post { updateLiveLabels() }
            }
        }.apply { setTextColor(0xFFB91C1C.toInt()) }, LinearLayout.LayoutParams(0, dp(50), 1f))
        page.addView(run, matchWrap().apply { topMargin = dp(8) })
        updateLiveLabels()
        return page
    }

    // DTC flux-locus shape label, mirroring the PC host's describe_mode_id DTC
    // branch. The firmware rebuilds the vertex table from DTCGEONORM's FOLD +
    // shape; here we only surface the human-readable geometry for the UI.
    private fun dtcFluxTypeLabel(segment: StrategySegment?): String {
        val seg = segment ?: return "十八边形磁链" // no DTC segment -> firmware default fallback
        return when (seg.dtcGeometryMode) {
            1 -> "自适应磁链(六/十八边)"
            2 -> "频率自适应磁链"
            else -> when (seg.dtcEdges) {
                DTC_EDGES_AUTO -> "自适应磁链"
                6 -> "六边形磁链"
                18 -> "十八边形磁链"
                else -> "${seg.dtcEdges}边形磁链"
            }
        }
    }

    private fun modeDisplayName(mode: String,
                                segment: StrategySegment? = accelSegments.firstOrNull { it.mode == "DTC" }): String =
        when (mode) {
            "ASYNC" -> "异步调制"
            "SYNC" -> "同步调制"
            "CHM" -> "同步调制 CHM"
            "DTC" -> "DTC（${dtcFluxTypeLabel(segment)}）"
            "SQUARE" -> "方波"
            "CASCADE" -> "级联调制"
            else -> mode
        }

    // Per-band carrier annotation. Mirrors the PC host rule: ASYNC shows the
    // carrier frequency in Hz, SYNC shows the carrier ratio (分频), and CHM/DTC/
    // SQUARE/CASCADE show no carrier.
    private fun bandCarrierText(segment: StrategySegment, banks: List<ChmBank>): String {
        return when (segment.mode) {
            "ASYNC" -> {
                val mid = (segment.frequencyStartHz + segment.frequencyEndHz) / 2.0
                " ｜ 载波 %.0f Hz".format(Locale.US, segment.carrierAt(mid, banks))
            }
            "SYNC" -> " ｜ 载波比 %d分频".format(Locale.US, segment.syncRatio)
            else -> ""
        }
    }

    // Live electrical readout carrier annotation. ASYNC -> carrier frequency in Hz
    // (already in t.carrierHz); SYNC -> carrier ratio (分频, recovered from
    // carrier Hz / fundamental Hz); CHM/DTC/SQUARE/CASCADE -> no carrier.
    private fun liveCarrierText(t: TelemetrySample): String {
        return when (currentModeId) {
            0 -> " ｜ 载波 %.0f Hz".format(Locale.US, t.carrierHz)
            1 -> {
                val ratio = if (currentFrequencyHz > 0.01) (t.carrierHz / currentFrequencyHz).roundToInt()
                            else t.carrierHz.roundToInt()
                " ｜ 载波比 %d分频".format(Locale.US, ratio)
            }
            else -> ""
        }
    }

    /**
     * GAIN has no "apply" button: slider drags and typed values go straight to
     * the firmware. UI events are debounced here; [gainSenderLoop] then sends
     * only the newest pending value, so a 200-step drag cannot flood USART2.
     */
    private fun scheduleGain(value: Double, delayMs: Long) {
        if (!value.isFinite() || value !in 0.0..2.0) return
        pendingGainRaw = (value * 100.0).roundToInt()
        mainHandler.removeCallbacks(gainApplyRunnable)
        if (delayMs <= 0L) mainHandler.post(gainApplyRunnable)
        else mainHandler.postDelayed(gainApplyRunnable, delayMs)
    }

    private fun requestGainRaw(raw: Int) {
        if (!connected) { toast("请先连接控制器"); return }
        synchronized(gainIoLock) {
            gainIoPending = raw
            if (gainIoActive) return   // running sender picks up the newest value
            gainIoActive = true
        }
        thread(name = "C8T6-gain") { gainSenderLoop() }
    }

    private fun gainSenderLoop() {
        try {
            while (true) {
                val target = synchronized(gainIoLock) {
                    val value = gainIoPending
                    gainIoPending = null
                    if (value == null) gainIoActive = false
                    value
                } ?: return
                if (target == lastAppliedGainRaw) continue
                try {
                    commandOk("GAIN,$target", "OK,GAIN,$target")
                    lastAppliedGainRaw = target
                    currentGain = target / 100.0
                    preferences().edit().putFloat("gain", currentGain.toFloat()).apply()
                    mainHandler.post { updateLiveLabels() }
                } catch (error: Exception) {
                    appendLog("ERROR GAIN,$target：${error.message}")
                    mainHandler.post { toast("倍率设置失败：${error.message}") }
                }
            }
        } finally {
            synchronized(gainIoLock) { gainIoActive = false }
        }
    }

    /** Final value of the cab GAIN lever, committed immediately on release. */
    private fun applyGainFromLever(gain: Double) = scheduleGain(gain, 0L)

    private fun valueCell(parent: LinearLayout, caption: String, initial: String): TextView {
        val cell = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(4), 0, dp(4), 0)
        }
        cell.addView(TextView(this).apply {
            text = caption
            textSize = 10f
            setTextColor(Palette.subtitle)
        })
        val value = TextView(this).apply {
            text = initial
            textSize = 16f
            typeface = Typeface.DEFAULT_BOLD
            setTextColor(Palette.heading)
            maxLines = 1
            ellipsize = android.text.TextUtils.TruncateAt.END
        }
        cell.addView(value)
        parent.addView(cell, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
        return value
    }

    private fun notchZoneText(notch: Int): String = when {
        notch == 0 -> "紧急制动"
        notch in 1..8 -> "制动位"
        notch == 9 -> "滑行 · 调制比斜坡"
        notch == 10 -> "惰行 · 保持频率"
        else -> "牵引位"
    }

    /** U-V line voltage scope, filling the page; controls stay above the trace. */
    private fun buildScopePage(): View {
        val page = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(8), dp(6), dp(8), dp(4))
        }
        val controls = hrow()
        val window = edit("窗口 ms (0～100)", preferences().getInt("wave_window_ms", 100).toString(), InputType.TYPE_CLASS_NUMBER)
        controls.addView(window, LinearLayout.LayoutParams(0, dp(48), 1f))
        controls.addView(button("开始采集") {
            startScope(window.text.toString().toIntOrNull() ?: Int.MIN_VALUE)
        }, weighted())
        controls.addView(button("停止采集") { stopScope() }, weighted())
        page.addView(controls, matchWrap())
        val second = hrow()
        second.addView(button("导出波形 CSV") {
            exportDocument("c8t6_uv_waveform.csv", scopeAcquisition.exportCsv(), "text/csv")
        }, weighted())
        second.addView(button("清空捕获") {
            scopeAcquisition.clearCapture(true)
            postScopeSnapshot()
        }, weighted())
        page.addView(second, matchWrap())
        val fluxRow = hrow()
        fluxRow.addView(button("导出磁链 CSV") { exportFluxCsv() }, weighted())
        scopeStatusText = TextView(this).apply {
            text = "流：等待采集"
            textSize = 10f
            maxLines = 2
            setTextColor(Palette.subtitle)
        }
        fluxRow.addView(scopeStatusText, LinearLayout.LayoutParams(0, dp(46), 1.25f))
        page.addView(fluxRow, matchWrap())

        val scope = UvScopeView(this)
        scopeView = scope
        scope.snapshot = scopeAcquisition.snapshot()
        // Fixed height (not layout_weight): a weighted view inside a ScrollView is
        // remeasured inconsistently across the ScrollView's measure passes, which
        // makes the waveform page jump/scroll during live updates.
        page.addView(scope, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT, dp(220)).apply { topMargin = dp(4) })

        // Flux-linkage trajectory occupies the space below the waveform.
        val flux = FluxTrajectoryView(this)
        fluxTrajectoryView = flux
        page.addView(flux, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT, dp(180)).apply { topMargin = dp(4) })

        val strip = card().apply { setPadding(dp(8), dp(6), dp(8), dp(6)) }
        val values = hrow()
        scopeFrequencyText = valueCell(values, "基波频率", "等待")
        scopeStrategyText = valueCell(values, "调制策略", "等待")
        scopeVoltageText = valueCell(values, "电压", "等待")
        strip.addView(values, matchWrap())
        page.addView(strip, matchWrap())
        updateLiveLabels()
        return page
    }

    /** 参数页：桌面版的其余功能区，用二级标签收纳，避免一级标签过多。 */
    private fun buildParamsPage(): View {
        val page = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        val chipScroll = HorizontalScrollView(this).apply {
            isHorizontalScrollBarEnabled = false
            setBackgroundColor(Palette.card)
        }
        val chipRow = hrow().apply { setPadding(dp(6), dp(5), dp(6), dp(5)) }
        paramsChips.clear()
        listOf("级位与速度", "波形 / GAIN", "硬件与遥测", "通信日志").forEachIndexed { index, title ->
            val chip = TextView(this).apply {
                text = title
                textSize = 12.5f
                gravity = Gravity.CENTER
                setPadding(dp(12), dp(8), dp(12), dp(8))
                setOnClickListener { selectParamsTab(index) }
            }
            paramsChips += chip
            chipRow.addView(chip, LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.WRAP_CONTENT, dp(36)).apply { rightMargin = dp(6) })
        }
        chipScroll.addView(chipRow)
        page.addView(chipScroll, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT))
        paramsHost = FrameLayout(this)
        page.addView(paramsHost, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f))
        selectParamsTab(preferences().getInt("params_tab", 0).coerceIn(0, 3))
        return page
    }

    private fun selectParamsTab(index: Int) {
        paramsTabIndex = index
        paramsChips.forEachIndexed { i, chip ->
            val selected = i == index
            chip.background = tabBackground(selected)
            chip.setTextColor(if (selected) Palette.heading else Palette.subtitle)
            chip.typeface = if (selected) Typeface.DEFAULT_BOLD else Typeface.DEFAULT
        }
        preferences().edit().putInt("params_tab", index).apply()
        val host = paramsHost ?: return
        host.removeAllViews()
        logText = null
        val content = when (index) {
            0 -> buildVehiclePage()
            1 -> buildWaveSettingsPage()
            2 -> buildHardwarePage()
            else -> buildLogPage()
        }
        host.addView(ScrollView(this).apply {
            isFillViewport = true
            setBackgroundColor(Palette.page)
            addView(content)
        })
    }

    private fun buildWaveSettingsPage(): View {
        val page = sectionPage()
        page.addView(section("全局调制比倍率 GAIN"))
        page.addView(label("GAIN 直接缩放输出调制比。拖动滑条或直接输入数值即实时下发，无需点击「应用」；连续拖动按 120 ms 节流并只发送最新值。", 12f), matchWrap())
        val gainRow = hrow()
        val gain = edit("GAIN 0.00～2.00", "%.2f".format(Locale.US, currentGain), numericInput())
        gainValueEdit = gain
        gainRow.addView(gain, LinearLayout.LayoutParams(0, dp(48), 1f))
        gainRow.addView(button("读取 GAIN") { readGain(gain) }, weighted())
        page.addView(gainRow, matchWrap())
        val gainWatcher = object : TextWatcher {
            override fun beforeTextChanged(s: CharSequence?, start: Int, count: Int, after: Int) = Unit
            override fun onTextChanged(s: CharSequence?, start: Int, before: Int, count: Int) = Unit
            override fun afterTextChanged(s: Editable?) {
                if (updatingGainUi) return
                val value = s?.toString()?.toDoubleOrNull() ?: return
                if (value !in 0.0..2.0) return
                updatingGainUi = true
                gainSeekBar?.progress = (value * 100.0).roundToInt().coerceIn(0, 200)
                updatingGainUi = false
                gainValueText?.text = "%.2f".format(Locale.US, value)
                scheduleGain(value, 350L)
            }
        }
        gain.addTextChangedListener(gainWatcher)
        gain.setOnFocusChangeListener { _, hasFocus ->
            if (!hasFocus) {
                val value = gain.text.toString().toDoubleOrNull()
                if (value != null) scheduleGain(value, 0L)
            }
        }
        val gainScale = SeekBar(this).apply {
            max = 200
            progress = (currentGain * 100.0).roundToInt().coerceIn(0, 200)
            setOnSeekBarChangeListener(object : SeekBar.OnSeekBarChangeListener {
                override fun onProgressChanged(seekBar: SeekBar?, progress: Int, fromUser: Boolean) {
                    if (!fromUser) return
                    val value = progress / 100.0
                    updatingGainUi = true
                    gain.setText("%.2f".format(Locale.US, value))
                    updatingGainUi = false
                    gainValueText?.text = "%.2f".format(Locale.US, value)
                    scheduleGain(value, 120L)
                }
                override fun onStartTrackingTouch(seekBar: SeekBar?) = Unit
                override fun onStopTrackingTouch(seekBar: SeekBar?) {
                    scheduleGain((seekBar?.progress ?: (currentGain * 100.0).roundToInt()) / 100.0, 0L)
                }
            })
        }
        gainSeekBar = gainScale
        page.addView(gainScale, matchWrap())

        page.addView(section("波形显示窗口"))
        val window = edit("显示窗口 ms (0～100)",
            preferences().getInt("wave_window_ms", 100).toString(), InputType.TYPE_CLASS_NUMBER)
        page.addView(window, matchWrap())
        page.addView(button("应用窗口长度") {
            val value = window.text.toString().toIntOrNull()?.coerceIn(0, 100)
            if (value == null) { toast("窗口长度需为 0～100 ms"); return@button }
            preferences().edit().putInt("wave_window_ms", value).apply()
            scopeAcquisition.windowMs = value
            toast("波形窗口长度已设为 $value ms；下一次开始采集生效")
        }, matchWrap())
        page.addView(section("运行控制"))
        val freqRow = hrow()
        val frequency = edit("基波频率 Hz", "%.1f".format(Locale.US, currentFrequencyHz),
            InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL)
        freqRow.addView(frequency, LinearLayout.LayoutParams(0, dp(48), 1f))
        freqRow.addView(button("设定频率") { setFrequency(frequency) }, weighted())
        page.addView(freqRow, matchWrap())
        return page
    }

    private fun buildCurrentPage(): View {
        val page = sectionPage()
        page.addView(section("三相电流与直流母线电压实时波形"))
        page.addView(label("四通道滚动曲线：Iu、Iv、Iw（A）及 Vdc（V）。数值来自固件 10 字段遥测流，支持自动量程、手动量程和 CSV 导出。", 12f), matchWrap())
        val controls = hrow()
        val interval = edit("遥测周期 ms", preferences().getInt("telemetry_ms", 10).toString(), InputType.TYPE_CLASS_NUMBER)
        controls.addView(interval, LinearLayout.LayoutParams(0, dp(48), 1f))
        controls.addView(button("启动遥测") { startTelemetry(interval) }, weighted())
        controls.addView(button("停止遥测") { stopTelemetry() }, weighted())
        page.addView(controls, matchWrap())
        val chartSettings = hrow()
        val window = edit("时间窗 ms", preferences().getInt("current_window_ms", 2000).toString(), InputType.TYPE_CLASS_NUMBER)
        chartSettings.addView(window, LinearLayout.LayoutParams(0, dp(46), 1f))
        val currentRange = edit("电流 ±A", preferences().getFloat("current_range", 5f).toString(), InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL)
        chartSettings.addView(currentRange, LinearLayout.LayoutParams(0, dp(46), 1f))
        val busRange = edit("母线 0..V", preferences().getFloat("bus_range", 50f).toString(), InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL)
        chartSettings.addView(busRange, LinearLayout.LayoutParams(0, dp(46), 1f))
        page.addView(chartSettings, matchWrap())
        val auto = CheckBox(this).apply { text = "自动量程"; isChecked = preferences().getBoolean("current_auto", true) }
        page.addView(auto, matchWrap())
        val chart = CurrentWaveformView(this).apply {
            windowMs = window.text.toString().toIntOrNull()?.coerceIn(100, 20_000) ?: 2000
            autoRange = auto.isChecked
            currentRangeA = currentRange.text.toString().toDoubleOrNull()?.coerceAtLeast(0.01) ?: 5.0
            busRangeV = busRange.text.toString().toDoubleOrNull()?.coerceAtLeast(0.01) ?: 50.0
        }
        currentView = chart
        page.addView(chart, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(600)))
        chart.setSamples(synchronized(telemetryLock) { telemetrySamples.toList() })
        val apply = button("应用显示设置 / 保存") {
            chart.windowMs = window.text.toString().toIntOrNull()?.coerceIn(100, 20_000) ?: 2000
            chart.autoRange = auto.isChecked
            chart.currentRangeA = currentRange.text.toString().toDoubleOrNull()?.coerceAtLeast(0.01) ?: 5.0
            chart.busRangeV = busRange.text.toString().toDoubleOrNull()?.coerceAtLeast(0.01) ?: 50.0
            val pref = preferences().edit().putInt("current_window_ms", chart.windowMs)
                .putBoolean("current_auto", chart.autoRange).putFloat("current_range", chart.currentRangeA.toFloat())
                .putFloat("bus_range", chart.busRangeV.toFloat()).apply()
            chart.invalidate(); toast("显示设置已保存")
        }
        page.addView(apply, matchWrap())
        page.addView(button("导出电流 / 母线 CSV") { exportCurrentCsv() }, matchWrap())
        return page
    }

    private fun buildStrategyPage(): View {
        val page = sectionPage()
        page.addView(section("加速 / 减速调制策略编辑器"))
        page.addView(label("策略模型与开关角名称来自工程内 poly_model.c/.h；这里不包含独立写死的开关角模型清单。连接固件后可读取并写入完整参数事务。", 12f), matchWrap())
        strategySameCheck = CheckBox(this).apply {
            text = "加速与减速使用相同策略"
            isChecked = sameAccelDecel
            setOnCheckedChangeListener { _, checked ->
                if (updatingStrategyUi) return@setOnCheckedChangeListener
                runCatching { if (strategyFormsA.isNotEmpty() || strategyFormsD.isNotEmpty()) captureVisibleStrategyForms() }
                sameAccelDecel = checked
                if (checked) decelSegments = accelSegments.map { it.deepCopy() }.toMutableList()
                persistLocalStrategyProfile()
                if (strategyEditorContainer != null) rebuildStrategyForms()
            }
        }
        page.addView(strategySameCheck, matchWrap())
        val bar = hrow()
        strategyGroupSpinner = spinner(listOf("加速策略 A", "减速策略 D"))
        strategyGroupSpinner?.setSelection(0)
        strategyGroupSpinner?.onItemSelectedListener = object : android.widget.AdapterView.OnItemSelectedListener {
            override fun onNothingSelected(parent: android.widget.AdapterView<*>?) = Unit
            override fun onItemSelected(parent: android.widget.AdapterView<*>?, view: View?, position: Int, id: Long) {
                if (updatingStrategyUi) return
                val nextGroup = if (position == 0) "A" else "D"
                if (nextGroup != activeEditorGroup) {
                    try { captureVisibleStrategyForms() }
                    catch (error: Exception) {
                        toast("当前频段参数尚未完成：${error.message}")
                        updatingStrategyUi = true
                        strategyGroupSpinner?.setSelection(if (activeEditorGroup == "A") 0 else 1)
                        updatingStrategyUi = false
                        return
                    }
                    activeEditorGroup = nextGroup
                    rebuildStrategyForms()
                }
            }
        }
        bar.addView(strategyGroupSpinner, LinearLayout.LayoutParams(0, dp(48), 1f))
        bar.addView(button("从固件读取") { runIo { readStrategiesFromFirmware() } }, weighted())
        bar.addView(button("保存本机") {
            runCatching { captureVisibleStrategyForms(); persistLocalStrategyProfile(); toast("加减速策略已保存到本机") }
                .onFailure { toast("本地策略保存失败：${it.message}") }
        }, weighted())
        bar.addView(button("写入固件") { applyStrategiesToFirmware() }, weighted())
        page.addView(bar, matchWrap())
        val modify = hrow()
        modify.addView(button("添加频段") { changeSegmentCount(true) }, weighted())
        modify.addView(button("删除末段") { changeSegmentCount(false) }, weighted())
        modify.addView(button("刷新曲线") { updateStrategyCurve() }, weighted())
        page.addView(modify, matchWrap())
        // Modulation ratio and carrier program are drawn as two separate
        // charts so each gets its own y-axis scale.
        page.addView(section("调制比曲线"))
        val curve = StrategyCurveView(this).apply {
            segments = accelSegments; banks = chmBanks
            title = "加速策略"; series = StrategySeries.RATIO
        }
        strategyCurveView = curve
        page.addView(curve, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(240)))
        page.addView(section("载波频率曲线"))
        val carrierCurve = StrategyCurveView(this).apply {
            segments = accelSegments; banks = chmBanks
            title = "加速策略"; series = StrategySeries.CARRIER
        }
        strategyCarrierCurveView = carrierCurve
        page.addView(carrierCurve, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(240)))

        // Host-side DTC flux-locus geometry preview, isomorphic to the firmware
        // dtc.c::build_geometry() and PC/dtc_geometry.py. The wire protocol
        // carries only FOLD + radius + shape; the MCU rebuilds the vertex table.
        page.addView(section("磁链轨迹几何预览（与固件 12c+6 几何同构）"))
        page.addView(label("内折六边形族 N = 12c+6 = 6×(2c+1)：c=0→6 边，c=1→18 边，c=2→30 边，"
            + "c=3→42 边，c=4→54 边，c=5→66 边……每多 12 边即每边多折一个角。"
            + "FOLD 控制折角，POLYGON_K = 1 − FOLD/60°；无量纲基准半径 R 只改变轨迹尺度。"
            + "固件按 DTCGEONORM 的 FOLD + shape 用定点整数重建整张几何表并进入 DTC 滞环 ISR，"
            + "上位机预览与固件同构。磁链边数填入具体值即为硬设置，严格按该边数重建；"
            + "只有填 AUTO 时才由几何模式/基波频率决定（高频可自然坍缩为六脉冲）。", 12f), matchWrap())
        val shapeSpinner = spinner(FluxShape.values().map { it.label })
        shapeSpinner.setSelection(FluxShape.FOLDED18.ordinal)
        page.addView(shapeSpinner, matchWrap())
        val followSettings = CheckBox(this).apply {
            text = "跟随当前 DTC 频段的边数设置（含 AUTO）"
            isChecked = true
        }
        page.addView(followSettings, matchWrap())
        val geometryRow = hrow()
        val foldPreview = edit("FOLD °（1～20）", "10.0", numericInput())
        val radiusPreview = edit("基准半径 R（0.001～4.000）", "1.0", numericInput())
        geometryRow.addView(foldPreview, LinearLayout.LayoutParams(0, dp(48), 1f))
        geometryRow.addView(radiusPreview, LinearLayout.LayoutParams(0, dp(48), 1f))
        page.addView(geometryRow, matchWrap())
        val firmwareOverlay = CheckBox(this).apply { text = "叠加固件 18 边几何对照（虚线）" }
        page.addView(firmwareOverlay, matchWrap())
        val geometryHint = label("", 11.5f)
        page.addView(geometryHint, matchWrap())
        val geometryPreview = FluxGeometryPreviewView(this)
        page.addView(geometryPreview, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT, dp(220)))

        fun refreshGeometryPreview() {
            val fold = foldPreview.text.toString().toDoubleOrNull()?.coerceIn(1.0, 20.0) ?: 10.0
            val radius = radiusPreview.text.toString().toDoubleOrNull()?.coerceIn(0.001, 4.0) ?: 1.0
            val shape = FluxShape.values().getOrNull(shapeSpinner.selectedItemPosition) ?: FluxShape.FOLDED18
            val dtc = accelSegments.firstOrNull { it.mode == "DTC" }
            val follow = followSettings.isChecked && dtc != null
            geometryPreview.followEdges = follow
            if (follow && dtc != null) {
                val freq = (dtc.frequencyStartHz + dtc.frequencyEndHz) / 2.0
                val requested = dtc.dtcEdges
                val edges = (if (requested == DTC_EDGES_AUTO)
                    FluxGeometry.autoEdgesForFrequency(freq) else requested)
                    .coerceIn(6, DTC_FIRMWARE_MAX_EDGES)
                geometryPreview.edges = edges
                geometryPreview.edgesLabel = if (requested == DTC_EDGES_AUTO)
                    "AUTO→${edges}边(f≈%.1fHz)".format(Locale.US, freq)
                else "${edges}边(固件)"
            }
            geometryPreview.shape = shape
            geometryPreview.foldDeg = fold
            geometryPreview.radius = radius
            geometryPreview.showFirmwareReference = firmwareOverlay.isChecked
            val followNote = if (follow) " 当前跟随 DTC 频段设置（${geometryPreview.edgesLabel}）。"
            else " 当前为手动选择的对比形状。"
            geometryHint.text = "POLYGON_K = %.6f（K = 1 − FOLD/60°）；N = 12c+6，FOLD 有效范围 1～20°。%s运行中修改几何参数后需停止并重新启动 DTC 才生效。".format(
                Locale.US, FluxGeometry.polygonK(fold), followNote)
        }
        val geometryWatcher = object : TextWatcher {
            override fun beforeTextChanged(s: CharSequence?, start: Int, count: Int, after: Int) = Unit
            override fun onTextChanged(s: CharSequence?, start: Int, before: Int, count: Int) = Unit
            override fun afterTextChanged(s: Editable?) { refreshGeometryPreview() }
        }
        foldPreview.addTextChangedListener(geometryWatcher)
        radiusPreview.addTextChangedListener(geometryWatcher)
        shapeSpinner.onItemSelectedListener = object : android.widget.AdapterView.OnItemSelectedListener {
            override fun onNothingSelected(parent: android.widget.AdapterView<*>?) = Unit
            override fun onItemSelected(parent: android.widget.AdapterView<*>?, view: View?, position: Int, id: Long) {
                refreshGeometryPreview()
            }
        }
        firmwareOverlay.setOnCheckedChangeListener { _, _ -> refreshGeometryPreview() }
        followSettings.setOnCheckedChangeListener { _, _ -> refreshGeometryPreview() }
        refreshGeometryPreview()

        page.addView(section("频段参数（完整字段）"))
        strategyEditorContainer = vbox()
        page.addView(strategyEditorContainer, matchWrap())
        rebuildStrategyForms()
        return page
    }

    private fun rebuildStrategyForms() {
        val container = strategyEditorContainer ?: return
        container.removeAllViews()
        val models = if (activeEditorGroup == "A") accelSegments else decelSegments
        val forms = if (activeEditorGroup == "A") strategyFormsA else strategyFormsD
        forms.clear()
        if (models.isEmpty()) {
            container.addView(label(
                "尚未从单片机读取调制策略。连接后会自动读取；也可点击“从固件读取”。\n"
                    + "读取成功前不能上传，本机不再提供默认策略。", 12.5f, false), matchWrap())
            updateStrategyCurve()
            return
        }
        models.forEachIndexed { index, model ->
            val form = SegmentForm(index, model)
            forms += form
            container.addView(form.view, matchWrap())
        }
        val editable = !(activeEditorGroup == "D" && sameAccelDecel)
        container.alpha = if (editable) 1f else 0.55f
        setViewTreeEnabled(container, editable)
        updateStrategyCurve()
    }

    private fun setViewTreeEnabled(view: View, enabled: Boolean) {
        view.isEnabled = enabled
        if (view is ViewGroup) {
            for (index in 0 until view.childCount) setViewTreeEnabled(view.getChildAt(index), enabled)
        }
    }

    private fun changeSegmentCount(add: Boolean) {
        try {
            require(!(activeEditorGroup == "D" && sameAccelDecel)) { "加速与减速使用相同策略时，请切换到加速策略编辑" }
            captureVisibleStrategyForms()
            val list = if (activeEditorGroup == "A") accelSegments else decelSegments
            require(list.isNotEmpty()) { "请先从固件读取调制策略" }
            if (add) {
                require(list.size < C8Protocol.MAX_SEGMENTS) { "固件最多支持 ${C8Protocol.MAX_SEGMENTS} 个频段" }
                val last = list.last()
                val middle = (last.frequencyStartHz + last.frequencyEndHz) / 2.0
                require(middle > last.frequencyStartHz && middle < last.frequencyEndHz) { "末段频率范围过小，不能继续拆分" }
                val oldEnd = last.frequencyEndHz
                last.frequencyEndHz = middle
                val newSegment = last.deepCopy().apply { frequencyStartHz = middle; frequencyEndHz = oldEnd }
                list += newSegment
            } else {
                require(list.size > 1) { "至少保留一个频段" }
                val removed = list.removeAt(list.lastIndex)
                list.last().frequencyEndHz = removed.frequencyEndHz
            }
            if (activeEditorGroup == "A" && sameAccelDecel) decelSegments = accelSegments.map { it.deepCopy() }.toMutableList()
            persistLocalStrategyProfile()
            rebuildStrategyForms()
        } catch (error: Exception) { toast("频段调整失败：${error.message}") }
    }

    private fun captureVisibleStrategyForms() {
        val models = if (activeEditorGroup == "A") accelSegments else decelSegments
        val forms = if (activeEditorGroup == "A") strategyFormsA else strategyFormsD
        val parsed = forms.map { it.toModel() }.toMutableList()
        models.clear(); models.addAll(parsed)
        if (activeEditorGroup == "A" && sameAccelDecel) decelSegments = parsed.map { it.deepCopy() }.toMutableList()
        updateStrategyCurve()
        persistLocalStrategyProfile()
    }

    private fun updateStrategyCurve() {
        val models = runCatching {
            if (activeEditorGroup == "A") strategyFormsA.map { it.toModel() } else strategyFormsD.map { it.toModel() }
        }.getOrElse { if (activeEditorGroup == "A") accelSegments else decelSegments }
        val title = if (activeEditorGroup == "A") "加速策略" else "减速策略"
        strategyCurveView?.let { curve ->
            curve.segments = models; curve.banks = chmBanks; curve.title = title
            curve.series = StrategySeries.RATIO
        }
        strategyCarrierCurveView?.let { curve ->
            curve.segments = models; curve.banks = chmBanks; curve.title = title
            curve.series = StrategySeries.CARRIER
        }
    }

    private inner class SegmentForm(val index: Int, val model: StrategySegment) {
        val view = vbox().apply {
            setPadding(dp(7), dp(6), dp(7), dp(6))
            setBackgroundColor(0xFFF2F5F8.toInt())
        }
        private val mode = spinner(listOf("ASYNC", "SYNC", "CHM", "DTC", "SQUARE", "CASCADE"))
        private val fStart = edit("频段起点 Hz", model.frequencyStartHz.toString(), numericInput())
        private val fEnd = edit("频段终点 Hz", model.frequencyEndHz.toString(), numericInput())
        private val carrierMode = spinner(listOf("FIXED", "AUTO"))
        private val carrierFixed = edit("固定载波 Hz", model.carrierFixedHz.toString(), numericInput())
        private val carrierStart = edit("载波起点 Hz", model.carrierStartHz.toString(), numericInput())
        private val carrierEnd = edit("载波终点 Hz", model.carrierEndHz.toString(), numericInput())
        private val carrierExp = edit("载波变化指数", model.carrierExponent.toString(), numericInput())
        private val waveform = spinner(waveformLabels())
        private val ratioMode = spinner(listOf("AUTO", "FIXED"))
        private val ratioFixed = edit("固定调制比 m（≥0，可过调制）", model.ratioFixed.toString(), numericInput())
        private val ratioStart = edit("调制比起点 m（≥0）", model.ratioStart.toString(), numericInput())
        private val ratioEnd = edit("调制比终点 m（≥0）", model.ratioEnd.toString(), numericInput())
        private val ratioExp = edit("调制比变化指数", model.ratioExponent.toString(), numericInput())
        // 与 PC 上位机同口径：界面显示等效电压比，线协议下发前折算为原始 m。
        private val ratioLimit = edit("调制比上限（等效电压比，默认=模式极限）",
            model.ratioLimit.toString(), numericInput())
        private var ratioLimitEdited = kotlin.math.abs(
            model.ratioLimit - ratioLimitDefault(model.mode, model.waveformId)) > 1e-6
        private var suppressLimitWatch = false
        private val comp = edit("调制比补偿", model.compensation.toString(), numericInput())
        private val syncRatio = edit("同步载波比（整数）", model.syncRatio.toString(), InputType.TYPE_CLASS_NUMBER)
        // CHM 两级选择：先选策略族（查表 / CP / EP），再选具体型号。
        private val chmFamilySpinner = spinner(BANK_FAMILIES)
        private val bankSpinner = spinner(bankLabelsForFamily(model.chmBankFamily))
        private val random = CheckBox(this@MainActivity).apply { text = "启用随机载波"; isChecked = model.randomEnabled }
        private val randomRange = edit("随机载波幅度 ±Hz", model.randomRangeHz.toString(), numericInput())
        private val randomInterval = edit("随机间隔 ms", model.randomIntervalMs.toString(), numericInput())
        private val hfi = CheckBox(this@MainActivity).apply { text = "启用高频注入 HFI"; isChecked = model.hfiEnabled }
        private val hfiFrequency = edit("HFI 注入频率 / 阶次", model.hfiFrequencyHz.toString(), numericInput())
        private val hfiAmplitude = edit("HFI 幅度 (0～2)", model.hfiAmplitude.toString(), numericInput())
        private val hfiHarmonic = CheckBox(this@MainActivity).apply { text = "HFI 谐波阶次模式"; isChecked = model.hfiHarmonic }
        private val hfiAmpProp = CheckBox(this@MainActivity).apply { text = "HFI 幅度按比例变化"; isChecked = model.hfiAmplitudeProportional }
        private val dtcSource = spinner(listOf("MODULATION", "FIXED_LOOP_WIDTH_MICROSECONDS"))
        private val dtcWidth = edit("DTC 环宽 μs", model.dtcLoopWidthMicroseconds.toString(), numericInput())
        private val dtcSmooth = CheckBox(this@MainActivity).apply { text = "DTC 环宽平滑"; isChecked = model.dtcLoopWidthSmoothingEnabled }
        private val dtcLowPass = CheckBox(this@MainActivity).apply { text = "DTC 环宽低通"; isChecked = model.dtcLoopWidthLowPassEnabled }
        private val dtcSampleHold = CheckBox(this@MainActivity).apply { text = "DTC 采样保持"; isChecked = model.dtcLoopWidthSampleHoldEnabled }
        private val dtcDelayMode = spinner(listOf("OFF", "FREQUENCY", "MODULATION", "BOTH"))
        private val dtcDelaySeconds = edit("DTC 延迟时间 s", model.dtcLoopWidthDelaySeconds.toString(), numericInput())
        private val dtcLowPassSeconds = edit("DTC 环宽低通时间 s", model.dtcLoopWidthLowPassSeconds.toString(), numericInput())
        private val dtcUpdates = edit("DTC 环宽调度刷新 Hz（1～100）", model.dtcLoopWidthUpdatesPerSecond.toString(), InputType.TYPE_CLASS_NUMBER)
        private val dtcGeometryMode = spinner(DTC_GEOMETRY_MODE_LABELS)
        private val dtcCurve = CheckBox(this@MainActivity).apply { text = "启用 DTC 频率曲线"; isChecked = model.useDtcLoopWidthCurve }
        private val dtcCurveY1 = edit("DTC 频率曲线 Y1", model.dtcLoopWidthCurveY1.toString(), numericInput())
        private val dtcCurveY2 = edit("DTC 频率曲线 Y2", model.dtcLoopWidthCurveY2.toString(), numericInput())
        private val dtcCurveExp = edit("DTC 频率曲线指数", model.dtcLoopWidthCurveExponent.toString(), numericInput())
        private val dtcMPow = CheckBox(this@MainActivity).apply { text = "启用 DTC 调制比幂函数"; isChecked = model.useDTCLoopWidthMPow }
        private val dtcMPowA = edit("DTC MPow A", model.dtcLoopWidthMPowA.toString(), numericInput())
        private val dtcMPowX1 = edit("DTC MPow X1", model.dtcLoopWidthMPowX1.toString(), numericInput())
        private val dtcMPowX2 = edit("DTC MPow X2", model.dtcLoopWidthMPowX2.toString(), numericInput())
        private val dtcMPowY1 = edit("DTC MPow Y1", model.dtcLoopWidthMPowY1.toString(), numericInput())
        private val dtcMPowY2 = edit("DTC MPow Y2", model.dtcLoopWidthMPowY2.toString(), numericInput())
        private val dtcPrewarm = CheckBox(this@MainActivity).apply { text = "DTC 预热环宽"; isChecked = model.dtcPrewarmEnabled }
        private val dtcCurvePreview = DtcCurveView(this@MainActivity)
        private val dtcFoldAngle = edit("DTC 内折折角 FOLD °（1～20）", model.dtcFoldAngleDeg.toString(), numericInput())
        private val dtcFluxRadius = edit("DTC 无量纲轨迹基准半径 R（默认1.0 n.u.）", model.dtcFluxRadiusNorm.toString(), numericInput())
        private val dtcFluxTrackLimit = edit("DTC 1/f 降低拐点标定 K（拐点≈K/10000 Hz）",
            model.dtcFluxTrackLimit.toString(), InputType.TYPE_CLASS_NUMBER)
        private val dtcEdgesSpinner = spinner(listOf("AUTO") + DTC_EDGES_CHOICES.map { it.toString() })
        private val dtc1FLimit = CheckBox(this@MainActivity).apply {
            text = "APK 1/f 钳位（可选，默认关闭；关闭时高频允许自然坍缩为六脉冲）"
            isChecked = model.dtcRatioLimit1F
        }
        private val chmEpEdge = edit("EP 边缘角 EDGE °（0～30，仅 EP 生效）",
            model.chmEpEdgeDeg.toString(), InputType.TYPE_CLASS_NUMBER)
        private val cascadeContainer = vbox()
        private val cascadeForms = mutableListOf<CascadeForm>()
        private val dynamicContainer = vbox()
        private var cascadeBuilt = false
        private var suppressListener = false
        private val rebuildListener = object : android.widget.AdapterView.OnItemSelectedListener {
            override fun onItemSelected(parent: android.widget.AdapterView<*>, v: android.view.View?, pos: Int, id: Long) {
                if (!suppressListener) rebuildDynamic()
            }
            override fun onNothingSelected(parent: android.widget.AdapterView<*>) {}
        }

        init {
            val heading = hrow()
            heading.addView(label("频段 ${index + 1}", 15f, true), LinearLayout.LayoutParams(0, dp(42), 1f))
            heading.addView(button("删除") { deleteSegmentAt(index) }, LinearLayout.LayoutParams(dp(80), dp(42)))
            view.addView(heading, matchWrap())
            addSpinnerRow(view, "调制模式", mode, model.mode)
            addInputRow(view, fStart); addInputRow(view, fEnd)
            view.addView(dynamicContainer, matchWrap())
            mode.onItemSelectedListener = rebuildListener
            carrierMode.onItemSelectedListener = rebuildListener
            ratioMode.onItemSelectedListener = rebuildListener
            waveform.onItemSelectedListener = rebuildListener
            chmFamilySpinner.onItemSelectedListener = rebuildListener
            ratioLimit.addTextChangedListener(object : TextWatcher {
                override fun beforeTextChanged(s: CharSequence?, start: Int, count: Int, after: Int) = Unit
                override fun onTextChanged(s: CharSequence?, start: Int, before: Int, count: Int) = Unit
                override fun afterTextChanged(s: Editable?) {
                    if (!suppressLimitWatch) ratioLimitEdited = true
                }
            })
            val curveWatcher = object : TextWatcher {
                override fun beforeTextChanged(s: CharSequence?, start: Int, count: Int, after: Int) = Unit
                override fun onTextChanged(s: CharSequence?, start: Int, before: Int, count: Int) = Unit
                override fun afterTextChanged(s: Editable?) { refreshDtcCurvePreview() }
            }
            listOf(dtcWidth, dtcCurveY1, dtcCurveY2, dtcCurveExp,
                dtcMPowA, dtcMPowX1, dtcMPowX2, dtcMPowY1, dtcMPowY2)
                .forEach { it.addTextChangedListener(curveWatcher) }
            dtcCurve.setOnCheckedChangeListener { _, _ -> refreshDtcCurvePreview() }
            dtcMPow.setOnCheckedChangeListener { _, _ -> refreshDtcCurvePreview() }
            random.setOnCheckedChangeListener { _v, _c -> if (!suppressListener) rebuildDynamic() }
            hfi.setOnCheckedChangeListener { _v, _c -> if (!suppressListener) rebuildDynamic() }
            // Seed every spinner from the stored model BEFORE the first dynamic
            // build. suppressListener absorbs the onItemSelected callbacks that
            // setSelection would otherwise fire, so the form is built exactly once
            // (and again harmlessly when the spinners are attached to the window).
            suppressListener = true
            mode.selectValue(model.mode)
            carrierMode.selectValue(model.carrierMode)
            ratioMode.selectValue(model.ratioMode)
            if (waveform.count > 0) waveform.setSelection(model.waveformId.coerceIn(0, waveform.count - 1))
            chmFamilySpinner.selectValue(model.chmBankFamily)
            bankSpinner.selectValue(bankLabel(model.bankId))
            dtcSource.selectValue(model.dtcLoopWidthSource)
            dtcDelayMode.selectValue(savedDelayMode())
            dtcGeometryMode.setSelection(model.dtcGeometryMode.coerceIn(0, DTC_GEOMETRY_MODE_LABELS.size - 1))
            // 非法的边数按固件行为钳到上限；合法 12c+6 族保持原值。
            if (model.dtcEdges != DTC_EDGES_AUTO && !dtcEdgesValid(model.dtcEdges)) {
                model.dtcEdges = 18
            } else if (model.dtcEdges > DTC_FIRMWARE_MAX_EDGES) {
                model.dtcEdges = DTC_FIRMWARE_MAX_EDGES
            }
            dtcEdgesSpinner.selectValue(if (model.dtcEdges == DTC_EDGES_AUTO) "AUTO"
                else model.dtcEdges.toString())
            suppressListener = false
            rebuildDynamic()
        }

        private fun savedDelayMode(): String = if (model.dtcLoopWidthDelayMode == "FIXED_DELAY") {
            if (model.dtcLoopWidthVariableDelayEnabled) "BOTH" else "OFF"
        } else model.dtcLoopWidthDelayMode

        private fun currentOr(spinner: Spinner, fallback: String): String =
            (spinner.selectedItem as? String) ?: fallback

        private fun doubleOf(field: EditText, fallback: Double): Double =
            field.text.toString().trim().toDoubleOrNull() ?: fallback

        private fun refreshDtcCurvePreview() {
            dtcCurvePreview.baseWidthUs = doubleOf(dtcWidth, DTC_LOOP_WIDTH_DEFAULT_US)
            dtcCurvePreview.curveEnabled = dtcCurve.isChecked
            dtcCurvePreview.curveY1 = doubleOf(dtcCurveY1, 1.1)
            dtcCurvePreview.curveY2 = doubleOf(dtcCurveY2, 1.1)
            dtcCurvePreview.curveExp = doubleOf(dtcCurveExp, 1.0)
            dtcCurvePreview.curveStartHz = doubleOf(fStart, 0.0)
            dtcCurvePreview.curveEndHz = doubleOf(fEnd, DTC_MAX_FUNDAMENTAL_HZ)
            dtcCurvePreview.mpowEnabled = dtcMPow.isChecked
            dtcCurvePreview.mpowX1 = doubleOf(dtcMPowX1, 0.0)
            dtcCurvePreview.mpowX2 = doubleOf(dtcMPowX2, DTC_MPOW_X2_DEFAULT)
            dtcCurvePreview.mpowA = doubleOf(dtcMPowA, 1.0)
            dtcCurvePreview.mpowY1 = doubleOf(dtcMPowY1, 1.0)
            dtcCurvePreview.mpowY2 = doubleOf(dtcMPowY2, 1.0)
            dtcCurvePreview.invalidate()
        }

        /** 未手工改过时，上限跟随模式/波形切换到该模式的物理极限。 */
        private fun applyRatioLimitDefault(force: Boolean = false) {
            if (ratioLimitEdited && !force) return
            val modeId = currentOr(mode, model.mode)
            val waveformId = waveform.selectedItemPosition.coerceIn(0, C8Protocol.WAVE_COUNT - 1)
            suppressLimitWatch = true
            try {
                ratioLimit.setText("%.6g".format(Locale.US,
                    ratioLimitDefault(modeId, waveformId)))
            } finally {
                suppressLimitWatch = false
            }
        }

        private fun rebuildDynamic() {
            if (suppressListener) return
            applyRatioLimitDefault()
            suppressListener = true
            try {
                // All fields below are reused members. Detach them from the old
                // rows before removeAllViews() so addView() never sees a child
                // that still belongs to a previous (now discarded) row.
                detachViews(
                    carrierMode, carrierFixed, carrierStart, carrierEnd, carrierExp,
                    waveform, ratioMode, ratioFixed, ratioStart, ratioEnd, ratioExp,
                    ratioLimit, comp, syncRatio, chmFamilySpinner, bankSpinner,
                    random, randomRange, randomInterval,
                    hfi, hfiFrequency, hfiAmplitude, hfiHarmonic, hfiAmpProp,
                    dtcSource, dtcWidth, dtcSmooth, dtcLowPass, dtcSampleHold,
                    dtcDelayMode, dtcDelaySeconds, dtcLowPassSeconds, dtcUpdates,
                    dtcGeometryMode, dtcCurve, dtcCurveY1, dtcCurveY2, dtcCurveExp,
                    dtcMPow, dtcMPowA, dtcMPowX1, dtcMPowX2, dtcMPowY1, dtcMPowY2,
                    dtcPrewarm, dtcCurvePreview, dtcFoldAngle, dtcFluxRadius,
                    dtcFluxTrackLimit, dtcEdgesSpinner, dtc1FLimit, chmEpEdge,
                    cascadeContainer)
                dynamicContainer.removeAllViews()
                when (mode.selectedItem?.toString() ?: "ASYNC") {
                    "ASYNC" -> buildAsync()
                    "SYNC" -> buildSync()
                    "CHM" -> buildChm()
                    "SQUARE" -> buildSquare()
                    "DTC" -> buildDtc()
                    "CASCADE" -> buildCascade()
                }
            } finally {
                suppressListener = false
            }
        }

        private fun addRatioBlock(parent: LinearLayout) {
            addSpinnerRow(parent, "调制比模式", ratioMode, currentOr(ratioMode, model.ratioMode))
            if ((ratioMode.selectedItem?.toString() ?: model.ratioMode) == "FIXED") {
                addInputRow(parent, ratioFixed)
            } else {
                addInputRow(parent, ratioStart); addInputRow(parent, ratioEnd); addInputRow(parent, ratioExp)
            }
            val limitRow = hrow()
            limitRow.addView(ratioLimit, LinearLayout.LayoutParams(0, dp(48), 1f))
            limitRow.addView(button("取默认") {
                ratioLimitEdited = false
                applyRatioLimitDefault(force = true)
            }, weighted())
            parent.addView(limitRow, matchWrap())
            parent.addView(label(
                "上限是固件真正执行的钳位值。SPWM/DPWM=1.000，THI_SINE=1.155，"
                    + "THI_TRIANGLE=1.131，开关角/级联=1.273，DTC=1.200；"
                    + "THI 在固件内已归一化，界面 1.155 对应原始 m=1.000，下发时自动折算。",
                11.5f, false), matchWrap())
            addInputRow(parent, comp)
        }

        private fun buildAsync() {
            addSpinnerRow(dynamicContainer, "载波模式", carrierMode, currentOr(carrierMode, model.carrierMode))
            if ((carrierMode.selectedItem?.toString() ?: model.carrierMode) == "FIXED") {
                addInputRow(dynamicContainer, carrierFixed)
            } else {
                addInputRow(dynamicContainer, carrierStart); addInputRow(dynamicContainer, carrierEnd); addInputRow(dynamicContainer, carrierExp)
            }
            addSpinnerRow(dynamicContainer, "参考波形", waveform, currentOr(waveform, waveformLabels()[model.waveformId.coerceIn(0, C8Protocol.WAVE_COUNT - 1)]))
            addRatioBlock(dynamicContainer)
            dynamicContainer.addView(random, matchWrap())
            if (random.isChecked) { addInputRow(dynamicContainer, randomRange); addInputRow(dynamicContainer, randomInterval) }
            dynamicContainer.addView(hfi, matchWrap())
            if (hfi.isChecked) {
                addInputRow(dynamicContainer, hfiFrequency); addInputRow(dynamicContainer, hfiAmplitude)
                dynamicContainer.addView(hfiHarmonic, matchWrap()); dynamicContainer.addView(hfiAmpProp, matchWrap())
            }
        }

        private fun buildSync() {
            addInputRow(dynamicContainer, syncRatio)
            addSpinnerRow(dynamicContainer, "参考波形", waveform, currentOr(waveform, waveformLabels()[model.waveformId.coerceIn(0, C8Protocol.WAVE_COUNT - 1)]))
            addRatioBlock(dynamicContainer)
        }

        private fun buildChm() {
            val family = chmFamilySpinner.selectedItem?.toString() ?: BANK_FAMILY_LOOKUP
            val labels = bankLabelsForFamily(family).ifEmpty { bankLabels() }
            val keep = bankSpinner.selectedItem?.toString()
            // rebuildDynamic() 已把 suppressListener 置为 true；这里替换 adapter
            // 和 setSelection 不会触发递归重建。
            bankSpinner.adapter = adapterFor(labels)
            val wanted = if (keep != null && keep in labels) keep else bankLabel(model.bankId)
            bankSpinner.selectValue(if (wanted in labels) wanted else labels.firstOrNull())
            addSpinnerRow(dynamicContainer, "策略族（先选族）", chmFamilySpinner, family)
            addSpinnerRow(dynamicContainer, "具体策略", bankSpinner,
                bankSpinner.selectedItem?.toString() ?: "")
            addInputRow(dynamicContainer, chmEpEdge)
            dynamicContainer.addView(label(
                "CP/EP 由固件实时计算开关角，没有本地查表模型；EDGE=<deg> 作为可选字段"
                    + "附加在本 CHM 频段参数行末尾，仅 EP 类策略生效（CP 忽略）。"
                    + "级联子策略为固定 19/25 字段，暂不支持 EDGE。", 12f, false), matchWrap())
            addRatioBlock(dynamicContainer)
        }

        private fun buildSquare() {
            dynamicContainer.addView(label("方波：调制比固定为 1.0，不使用载波与电流采样，无需额外参数。", 12f, false), matchWrap())
        }

        private fun buildDtc() {
            dynamicContainer.addView(section("DTC 磁链滞环设置（直接磁链矢量切换，按磁链到达边界换向）"), matchWrap())
            addSpinnerRow(dynamicContainer, "DTC 环宽来源", dtcSource, model.dtcLoopWidthSource)
            addInputRow(dynamicContainer, dtcWidth)
            dynamicContainer.addView(dtcSmooth, matchWrap()); dynamicContainer.addView(dtcLowPass, matchWrap()); dynamicContainer.addView(dtcSampleHold, matchWrap())
            addSpinnerRow(dynamicContainer, "DTC 延迟模式", dtcDelayMode, savedDelayMode())
            addInputRow(dynamicContainer, dtcDelaySeconds)
            addInputRow(dynamicContainer, dtcLowPassSeconds)
            addInputRow(dynamicContainer, dtcUpdates)
            dynamicContainer.addView(dtcCurve, matchWrap())
            addInputRow(dynamicContainer, dtcCurveY1); addInputRow(dynamicContainer, dtcCurveY2); addInputRow(dynamicContainer, dtcCurveExp)
            dynamicContainer.addView(dtcMPow, matchWrap())
            addInputRow(dynamicContainer, dtcMPowA); addInputRow(dynamicContainer, dtcMPowX1); addInputRow(dynamicContainer, dtcMPowX2)
            addInputRow(dynamicContainer, dtcMPowY1); addInputRow(dynamicContainer, dtcMPowY2)
            dynamicContainer.addView(dtcPrewarm, matchWrap())
            dynamicContainer.addView(label(
                "DTC 曲线：频率环宽 W(f)=Y1+(Y2−Y1)·(f/400)^exp（μs）；"
                    + "调制比增益 G(m)=Y1+(Y2−Y1)·((m−X1)/(X2−X1))^A，最终环宽 = W×G。"
                    + "Y1=Y2、Y1m=Y2m 时为平线；指数 <1 早期上升快，>1 后期上升快。"
                    + "曲线改变滞环带宽：环宽越大开关越少、低频越安静，但电流纹波越大；"
                    + "环宽越小跟踪越紧，但开关损耗与音高上升。", 12f, false), matchWrap())
            dynamicContainer.addView(dtcCurvePreview, LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.MATCH_PARENT, dp(280)))
            refreshDtcCurvePreview()
            addInputRow(dynamicContainer, dtcFoldAngle); addInputRow(dynamicContainer, dtcFluxRadius)
            addSpinnerRow(dynamicContainer, "几何模式（APK 提供的几种方式）", dtcGeometryMode,
                DTC_GEOMETRY_MODE_LABELS[dtcGeometryMode.selectedItemPosition])
            addSpinnerRow(dynamicContainer, "磁链边数（选 AUTO 才由模式决定）", dtcEdgesSpinner,
                dtcEdgesSpinner.selectedItem?.toString() ?: "18")
            dynamicContainer.addView(dtc1FLimit, matchWrap())
            addInputRow(dynamicContainer, dtcFluxTrackLimit)
            dynamicContainer.addView(label(
                "12c+6 通用边数族：N = 6/18/30/42/54/66…，每多 12 边即每边多折一个角。"
                    + "固件按 FOLD + shape 用定点整数实时重建整张几何表并进入 DTC 滞环 ISR，"
                    + "与上位机预览同构。边数栏填入具体值即为硬设置，严格按该边数重建；"
                    + "只有选 AUTO 时才由几何模式/频率决定。"
                    + "当前固件编译上限 ${DTC_FIRMWARE_MAX_EDGES} 边，更高边数自动钳到该上限。"
                    + "POLYGON_K = 1 − FOLD/60° 由 FOLD 自动确定。", 12f, false), matchWrap())
        }

        private fun buildCascade() {
            dynamicContainer.addView(section("级联子策略（CASCADE 模式使用）"), matchWrap())
            val cascadeButtons = hrow()
            cascadeButtons.addView(button("添加级联子策略") { addCascade() }, weighted())
            cascadeButtons.addView(button("删除末个子策略") { removeCascade() }, weighted())
            dynamicContainer.addView(cascadeButtons, matchWrap())
            dynamicContainer.addView(cascadeContainer, matchWrap())
            if (!cascadeBuilt) {
                val sourceTiers = model.cascadeTiers.ifEmpty { mutableListOf(CascadeTier()) }
                sourceTiers.forEach { addCascade(it) }
                cascadeBuilt = true
            }
        }

        private fun addCascade(tier: CascadeTier = CascadeTier()) {
            val form = CascadeForm(cascadeForms.size, tier)
            cascadeForms += form
            cascadeContainer.addView(form.view, matchWrap())
        }
        private fun removeCascade() {
            if (cascadeForms.isNotEmpty()) {
                cascadeForms.removeAt(cascadeForms.lastIndex)
                cascadeContainer.removeViewAt(cascadeContainer.childCount - 1)
            }
        }
        fun toModel(): StrategySegment {
            val result = StrategySegment(
                mode = mode.selectedItem.toString(),
                frequencyStartHz = fStart.number("频段起点"), frequencyEndHz = fEnd.number("频段终点"),
                carrierMode = carrierMode.selectedItem.toString(),
                carrierFixedHz = carrierFixed.number("固定载波"), carrierStartHz = carrierStart.number("载波起点"),
                carrierEndHz = carrierEnd.number("载波终点"), carrierExponent = carrierExp.number("载波指数"),
                waveformId = waveform.selectedItemPosition,
                ratioMode = ratioMode.selectedItem.toString(), ratioFixed = ratioFixed.number("固定调制比"),
                ratioStart = ratioStart.number("调制比起点"), ratioEnd = ratioEnd.number("调制比终点"),
                ratioExponent = ratioExp.number("调制比指数"),
                ratioLimit = ratioLimit.number("调制比上限"),
                compensation = comp.number("调制比补偿"), syncRatio = syncRatio.text.toString().toIntOrNull() ?: 15,
                bankId = selectedBankId(bankSpinner), randomEnabled = random.isChecked,
                randomRangeHz = randomRange.number("随机幅度"), randomIntervalMs = randomInterval.number("随机间隔"),
                hfiEnabled = hfi.isChecked, hfiFrequencyHz = hfiFrequency.number("HFI 频率"),
                hfiAmplitude = hfiAmplitude.number("HFI 幅度"), hfiHarmonic = hfiHarmonic.isChecked,
                hfiAmplitudeProportional = hfiAmpProp.isChecked,
                dtcLoopWidthSource = dtcSource.selectedItem.toString(),
                dtcLoopWidthMicroseconds = dtcWidth.number("DTC 环宽微秒"),
                dtcLoopWidthSmoothingEnabled = dtcSmooth.isChecked,
                dtcLoopWidthLowPassEnabled = dtcLowPass.isChecked,
                dtcLoopWidthSampleHoldEnabled = dtcSampleHold.isChecked,
                dtcLoopWidthVariableDelayEnabled = false,
                dtcLoopWidthDelayMode = dtcDelayMode.selectedItem.toString(),
                dtcLoopWidthDelaySeconds = dtcDelaySeconds.number("DTC 延迟时间"),
                dtcLoopWidthLowPassSeconds = dtcLowPassSeconds.number("DTC 环宽低通时间"),
                dtcLoopWidthUpdatesPerSecond = dtcUpdates.number("DTC 环宽调度刷新").toInt(),
                dtcGeometryMode = dtcGeometryMode.selectedItemPosition,
                useDtcLoopWidthCurve = dtcCurve.isChecked,
                dtcLoopWidthCurveY1 = dtcCurveY1.number("DTC 曲线 Y1"),
                dtcLoopWidthCurveY2 = dtcCurveY2.number("DTC 曲线 Y2"),
                dtcLoopWidthCurveExponent = dtcCurveExp.number("DTC 曲线指数"),
                useDTCLoopWidthMPow = dtcMPow.isChecked,
                dtcLoopWidthMPowA = dtcMPowA.number("DTC MPow A"),
                dtcLoopWidthMPowX1 = dtcMPowX1.number("DTC MPow X1"),
                dtcLoopWidthMPowX2 = dtcMPowX2.number("DTC MPow X2"),
                dtcLoopWidthMPowY1 = dtcMPowY1.number("DTC MPow Y1"),
                dtcLoopWidthMPowY2 = dtcMPowY2.number("DTC MPow Y2"),
                dtcPrewarmEnabled = dtcPrewarm.isChecked,
                dtcFoldAngleDeg = dtcFoldAngle.number("DTC FOLD"),
                dtcFluxRadiusNorm = dtcFluxRadius.number("DTC 无量纲轨迹基准半径"),
                dtcEdges = when (val e = dtcEdgesSpinner.selectedItem?.toString()) {
                    null, "AUTO" -> DTC_EDGES_AUTO
                    else -> e.toIntOrNull() ?: 18
                },
                dtcRatioLimit1F = dtc1FLimit.isChecked,
                dtcFluxTrackLimit = dtcFluxTrackLimit.number("DTC 1/f 拐点标定 K").toInt(),
                chmBankFamily = chmFamilySpinner.selectedItem?.toString() ?: BANK_FAMILY_LOOKUP,
                chmEpEdgeDeg = chmEpEdge.text.toString().trim().toIntOrNull() ?: 12
            )
            result.cascadeTiers.addAll(cascadeForms.map { it.toModel() })
            return result
        }
    }

    private inner class CascadeForm(val index: Int, val tier: CascadeTier) {
        val view = vbox().apply { setPadding(dp(7), dp(5), dp(7), dp(5)); setBackgroundColor(0xFFE9EEF3.toInt()) }
        private val ratioMin = edit("调制比区间下限", tier.ratioMin.toString(), numericInput())
        private val ratioMax = edit("级联区间终点 m <", tier.ratioMax.toString(), numericInput())
        private val mode = spinner(listOf("ASYNC", "SYNC", "CHM", "SQUARE"))
        private val carrierMode = spinner(listOf("FIXED", "AUTO"))
        private val carrierFixed = edit("固定载波 Hz", tier.carrierFixed.toString(), numericInput())
        private val carrierStart = edit("载波起点 Hz", tier.carrierStart.toString(), numericInput())
        private val carrierEnd = edit("载波终点 Hz", tier.carrierEnd.toString(), numericInput())
        private val carrierExp = edit("载波指数", tier.carrierExponent.toString(), numericInput())
        private val waveform = spinner(waveformLabels())
        private val syncRatio = edit("同步载波比", tier.syncRatio.toString(), InputType.TYPE_CLASS_NUMBER)
        private val familySpinner = spinner(BANK_FAMILIES)
        private val bank = spinner(bankLabelsForFamily(bankFamilyOf(tier.bankId)))
        private val random = CheckBox(this@MainActivity).apply { text = "启用随机载波"; isChecked = tier.randomEnabled }
        private val randomRange = edit("随机幅度 ±Hz", tier.randomRangeHz.toString(), numericInput())
        private val randomInterval = edit("随机间隔 ms", tier.randomIntervalMs.toString(), numericInput())
        private val hfi = CheckBox(this@MainActivity).apply { text = "启用 HFI"; isChecked = tier.hfiEnabled }
        private val hfiFrequency = edit("HFI 频率 / 阶次", tier.hfiFrequencyHz.toString(), numericInput())
        private val hfiAmplitude = edit("HFI 幅度", tier.hfiAmplitude.toString(), numericInput())
        private val hfiHarmonic = CheckBox(this@MainActivity).apply { text = "HFI 谐波模式"; isChecked = tier.hfiHarmonic }
        private val hfiProp = CheckBox(this@MainActivity).apply { text = "HFI 幅度按比例变化"; isChecked = tier.hfiAmplitudeProportional }
        private val dynamicContainer = vbox()
        private val rebuildListener = object : android.widget.AdapterView.OnItemSelectedListener {
            override fun onItemSelected(parent: android.widget.AdapterView<*>, v: android.view.View?, pos: Int, id: Long) {
                if (!suppressListener) rebuildDynamic()
            }
            override fun onNothingSelected(parent: android.widget.AdapterView<*>) {}
        }
        private var suppressListener = false
        private fun currentOr(spinner: Spinner, fallback: String): String = (spinner.selectedItem as? String) ?: fallback

        init {
            view.addView(label("级联子策略 ${index + 1}", 13f, true), matchWrap())
            addInputRow(view, ratioMin); addInputRow(view, ratioMax)
            addSpinnerRow(view, "子策略模式", mode, tier.mode)
            view.addView(dynamicContainer, matchWrap())
            mode.onItemSelectedListener = rebuildListener
            carrierMode.onItemSelectedListener = rebuildListener
            familySpinner.onItemSelectedListener = rebuildListener
            suppressListener = true
            mode.selectValue(tier.mode)
            carrierMode.selectValue(tier.carrierMode)
            familySpinner.selectValue(bankFamilyOf(tier.bankId))
            if (waveform.count > 0) waveform.setSelection(tier.waveformId.coerceIn(0, waveform.count - 1))
            bank.selectValue(bankLabel(tier.bankId))
            suppressListener = false
            rebuildDynamic()
        }

        private fun rebuildDynamic() {
            if (suppressListener) return
            suppressListener = true
            try {
                detachViews(
                    carrierMode, carrierFixed, carrierStart, carrierEnd, carrierExp,
                    waveform, syncRatio, familySpinner, bank,
                    random, randomRange, randomInterval,
                    hfi, hfiFrequency, hfiAmplitude, hfiHarmonic, hfiProp)
                dynamicContainer.removeAllViews()
                when (mode.selectedItem?.toString() ?: "ASYNC") {
                    "ASYNC" -> buildAsync()
                    "SYNC" -> buildSync()
                    "CHM" -> buildChm()
                    "SQUARE" -> buildSquare()
                    else -> buildAsync()
                }
            } finally { suppressListener = false }
        }
        private fun buildAsync() {
            addSpinnerRow(dynamicContainer, "载波模式", carrierMode, currentOr(carrierMode, tier.carrierMode))
            if ((carrierMode.selectedItem?.toString() ?: tier.carrierMode) == "FIXED") addInputRow(dynamicContainer, carrierFixed)
            else { addInputRow(dynamicContainer, carrierStart); addInputRow(dynamicContainer, carrierEnd); addInputRow(dynamicContainer, carrierExp) }
            addSpinnerRow(dynamicContainer, "参考波形", waveform, currentOr(waveform, waveformLabels()[tier.waveformId.coerceIn(0, C8Protocol.WAVE_COUNT - 1)]))
            dynamicContainer.addView(random, matchWrap())
            if (random.isChecked) { addInputRow(dynamicContainer, randomRange); addInputRow(dynamicContainer, randomInterval) }
            dynamicContainer.addView(hfi, matchWrap())
            if (hfi.isChecked) { addInputRow(dynamicContainer, hfiFrequency); addInputRow(dynamicContainer, hfiAmplitude); dynamicContainer.addView(hfiHarmonic, matchWrap()); dynamicContainer.addView(hfiProp, matchWrap()) }
        }
        private fun buildSync() {
            addInputRow(dynamicContainer, syncRatio)
            addSpinnerRow(dynamicContainer, "参考波形", waveform, currentOr(waveform, waveformLabels()[tier.waveformId.coerceIn(0, C8Protocol.WAVE_COUNT - 1)]))
        }
        private fun buildChm() {
            val family = familySpinner.selectedItem?.toString() ?: BANK_FAMILY_LOOKUP
            val labels = bankLabelsForFamily(family).ifEmpty { bankLabels() }
            val keep = bank.selectedItem?.toString()
            bank.adapter = adapterFor(labels)
            val wanted = if (keep != null && keep in labels) keep else bankLabel(tier.bankId)
            bank.selectValue(if (wanted in labels) wanted else labels.firstOrNull())
            addSpinnerRow(dynamicContainer, "策略族（先选族）", familySpinner, family)
            addSpinnerRow(dynamicContainer, "具体策略", bank, bank.selectedItem?.toString() ?: "")
        }
        private fun buildSquare() {
            dynamicContainer.addView(label("方波：调制比固定为 1.0，无需载波与调制比设置。", 12f, false), matchWrap())
        }
        fun toModel() = CascadeTier(
            ratioMin = ratioMin.number("级联调制比下限"), ratioMax = ratioMax.number("级联调制比上限"),
            mode = mode.selectedItem.toString(), carrierMode = carrierMode.selectedItem.toString(),
            carrierFixed = carrierFixed.number("固定载波"), carrierStart = carrierStart.number("载波起点"),
            carrierEnd = carrierEnd.number("载波终点"), carrierExponent = carrierExp.number("载波指数"),
            waveformId = waveform.selectedItemPosition, syncRatio = syncRatio.text.toString().toIntOrNull() ?: 15,
            bankId = selectedBankId(bank), randomEnabled = random.isChecked,
            randomRangeHz = randomRange.number("随机幅度"), randomIntervalMs = randomInterval.number("随机间隔"),
            hfiEnabled = hfi.isChecked, hfiFrequencyHz = hfiFrequency.number("HFI 频率"),
            hfiAmplitude = hfiAmplitude.number("HFI 幅度"), hfiHarmonic = hfiHarmonic.isChecked,
            hfiAmplitudeProportional = hfiProp.isChecked
        )
    }

    private fun deleteSegmentAt(index: Int) {
        try {
            captureVisibleStrategyForms()
            val list = if (activeEditorGroup == "A") accelSegments else decelSegments
            require(list.size > 1) { "至少保留一个频段" }
            val i = index.coerceIn(0, list.lastIndex)
            val removed = list.removeAt(i)
            if (i == 0) list[0].frequencyStartHz = 0.0 else list[i - 1].frequencyEndHz = removed.frequencyEndHz
            if (activeEditorGroup == "A" && sameAccelDecel) decelSegments = list.map { it.deepCopy() }.toMutableList()
            persistLocalStrategyProfile()
            rebuildStrategyForms()
        } catch (error: Exception) { toast("删除频段失败：${error.message}") }
    }

    private fun readStrategiesFromFirmware() {
        parameterIoActive = true
        try {
            val meta = sendAndWait("PARAM,GET,META", 3000) { it.startsWith("PARAM,META,") }
            val m = meta.split(',')
            require(m.size == 7) { "PARAM,META 字段数量错误：$meta" }
            val same = m[2] == "1"
            val aCount = m[3].toInt(); val dCount = m[4].toInt()
            val aTiers = m[5].toInt(); val dTiers = m[6].toInt()
            val a = readStrategyGroup("A", aCount, aTiers)
            val d = if (same) a.map { it.deepCopy() }.toMutableList() else readStrategyGroup("D", dCount, dTiers)
            accelSegments = a; decelSegments = d; sameAccelDecel = same
            persistLocalStrategyProfile()
            runOnUiThread {
                updatingStrategyUi = true
                strategySameCheck?.isChecked = same
                strategyGroupSpinner?.setSelection(0)
                activeEditorGroup = "A"
                updatingStrategyUi = false
                rebuildStrategyForms()
                appendLog("加减速策略读取成功：A=${a.size} 段，D=${d.size} 段；级联=${aTiers + dTiers}")
                toast("策略参数读取成功")
            }
        } catch (error: Exception) { runOnUiThread { appendLog("读取策略失败：${error.message}"); toast("读取策略失败：${error.message}") } }
        finally { parameterIoActive = false }
    }

    private fun readStrategyGroup(group: String, expectedSegments: Int, expectedTiers: Int): MutableList<StrategySegment> {
        sendLine("PARAM,GET,$group")
        val segments = mutableMapOf<Int, StrategySegment>()
        val tiers = mutableListOf<Triple<Int, Int, CascadeTier>>()
        val deadline = SystemClock.elapsedRealtime() + 30_000L
        var finished = false
        while (SystemClock.elapsedRealtime() < deadline && !finished) {
            val line = responseLines.poll(300, java.util.concurrent.TimeUnit.MILLISECONDS) ?: continue
            if (line.startsWith("ERR,PARAM")) throw IOException(line)
            when {
                line.startsWith("PARAM,SEG,$group,") -> {
                    val fields = line.split(',')
                    require(fields.size >= 5)
                    val index = fields[3].toInt()
                    val tag = if (group == "A") "ASEG" else "DSEG"
                    val segmentLine = (listOf(tag) + fields.drop(3)).joinToString(",")
                    segments[index] = StrategySegment.parseProtocolLine(segmentLine)
                }
                line.startsWith("PARAM,CASCADE,$group,") -> {
                    val fields = line.split(',')
                    tiers += StrategySegment.parseCascadeProtocol(fields)
                }
                line.startsWith("PARAM,END,$group,") -> {
                    val f = line.split(',')
                    require(f.size == 5 && f[3].toInt() == expectedSegments && f[4].toInt() == expectedTiers) { "参数表结束标记与 META 不一致：$line" }
                    finished = true
                }
            }
        }
        require(finished) { "$group 参数表读取超时" }
        require(segments.size == expectedSegments) { "$group 参数段数量错误：${segments.size}/$expectedSegments" }
        require(tiers.size == expectedTiers) { "$group 级联段数量错误：${tiers.size}/$expectedTiers" }
        val out = (0 until expectedSegments).map { idx -> segments[idx] ?: error("缺少 $group 频段 $idx") }.toMutableList()
        tiers.groupBy { it.first }.forEach { (parent, entries) ->
            require(parent in out.indices) { "级联父频段索引越界" }
            out[parent].cascadeTiers.clear()
            entries.sortedBy { it.second }.forEach { out[parent].cascadeTiers += it.third }
        }
        return out
    }

    private fun applyStrategiesToFirmware() {
        val a: List<StrategySegment>
        val d: List<StrategySegment>
        val same: Boolean
        val aTierCount: Int
        val dTierCount: Int
        try {
            captureVisibleStrategyForms()
            require(accelSegments.isNotEmpty() && decelSegments.isNotEmpty()) {
                "尚未从单片机读取调制策略，不能上传"
            }
            same = sameAccelDecel
            a = accelSegments.map { it.deepCopy() }
            d = if (same) a.map { it.deepCopy() } else decelSegments.map { it.deepCopy() }
            aTierCount = validateStrategyRanges(a, "加速", chmBanks.map { it.id }.toSet())
            dTierCount = if (same) aTierCount else validateStrategyRanges(d, "减速", chmBanks.map { it.id }.toSet())
            require(!same || a.size == d.size)
        } catch (error: Exception) {
            toast("策略参数检查失败：${error.message}")
            return
        }
        runIo {
            parameterIoActive = true
            try {
                val begin = "PARAM,BEGIN,${a.size},${d.size},${if (same) 1 else 0},$aTierCount,$dTierCount"
                try {
                    commandOk(begin, "OK,PARAM,BEGIN")
                } catch (locked: IOException) {
                    // A previous upload was left open on the firmware side (a row
                    // timed out, the ABORT reply was lost, or the board was mid
                    // transaction when this session connected). Clear it and start
                    // over once, instead of failing every later upload until the
                    // board is reset or the link is reconnected.
                    if (locked.message != "ERR,PARAM,TRANSACTION_ACTIVE") throw locked
                    appendLog("固件仍有未结束的参数事务，先发送 PARAM,ABORT 后重试")
                    runCatching { commandOk("PARAM,ABORT", "OK,PARAM,ABORT") }
                    commandOk(begin, "OK,PARAM,BEGIN")
                }
                try {
                applyStrategyGroup("A", a)
                commandOk("PARAM,GROUP,COMMIT,A", "OK,PARAM,GROUP,COMMIT,A")
                if (!same) {
                    applyStrategyGroup("D", d)
                    commandOk("PARAM,GROUP,COMMIT,D", "OK,PARAM,GROUP,COMMIT,D")
                }
                    commandOk("PARAM,COMMIT", "OK,PARAM,COMMIT")
                    mainHandler.post { persistLocalStrategyProfile() }
                } catch (error: Exception) {
                    runCatching { commandOk("PARAM,ABORT", "OK,PARAM,ABORT") }
                    throw error
                }
                runOnUiThread { appendLog("加减速策略已提交：A=${a.size} 段、D=${d.size} 段；固件在原基波频率恢复输出。"); toast("策略写入成功") }
            } finally {
                parameterIoActive = false
            }
        }
    }

    private fun applyStrategyGroup(group: String, list: List<StrategySegment>) {
        val tag = if (group == "A") "ASEG" else "DSEG"
        list.forEachIndexed { index, segment ->
            val fields = segment.toProtocolLine(tag, index, chmBanks.map { it.id }.toSet()).split(',')
            val command = (listOf("PARAM", "SEG", group) + fields.drop(1)).joinToString(",")
            commandOk(command, "OK,PARAM,SEG,$group,$index")
        }
        var globalIndex = 0
        list.forEachIndexed { parentIndex, segment ->
            segment.cascadeTiers.forEachIndexed { localIndex, tier ->
                val command = tier.toProtocol(group, globalIndex, parentIndex, localIndex, chmBanks.map { it.id }.toSet())
                commandOk(command, "OK,PARAM,CASCADE,$group,$globalIndex")
                globalIndex++
            }
        }
    }

    /** Persist editable A/D tables locally so offline edits survive app restarts. */
    private fun persistLocalStrategyProfile() {
        runCatching {
            val validIds = chmBanks.map { it.id }.toSet()
            fun encodeGroup(group: String, list: List<StrategySegment>): JSONObject {
                val segmentRows = JSONArray()
                val cascadeRows = JSONArray()
                var globalIndex = 0
                val tag = if (group == "A") "ASEG" else "DSEG"
                list.forEachIndexed { parent, segment ->
                    segmentRows.put(segment.toProtocolLine(tag, parent, validIds))
                    segment.cascadeTiers.forEachIndexed { local, tier ->
                        cascadeRows.put(tier.toProtocol(group, globalIndex, parent, local, validIds))
                        globalIndex++
                    }
                }
                return JSONObject().put("segments", segmentRows).put("cascade", cascadeRows)
            }
            val root = JSONObject()
                .put("version", 1)
                .put("same", sameAccelDecel)
                .put("A", encodeGroup("A", accelSegments))
                .put("D", encodeGroup("D", if (sameAccelDecel) accelSegments else decelSegments))
            preferences().edit().putString("strategy_profile", root.toString()).apply()
        }.onFailure { appendLog("WARN 本地策略缓存未保存：${it.message}") }
    }

    private fun restoreLocalStrategyProfile() {
        val raw = preferences().getString("strategy_profile", null) ?: return
        runCatching {
            val root = JSONObject(raw)
            require(root.optInt("version", 0) == 1) { "本地策略缓存版本不支持" }
            val validIds = chmBanks.map { it.id }.toSet()
            fun decodeGroup(group: String): MutableList<StrategySegment> {
                val section = root.getJSONObject(group)
                val rows = section.getJSONArray("segments")
                require(rows.length() in 1..C8Protocol.MAX_SEGMENTS)
                val tag = if (group == "A") "ASEG" else "DSEG"
                val result = (0 until rows.length()).map { index ->
                    val line = rows.getString(index)
                    val parsed = StrategySegment.parseProtocolLine(line)
                    require(line.startsWith("$tag,"))
                    parsed
                }.toMutableList()
                val tierRows = section.getJSONArray("cascade")
                require(tierRows.length() <= C8Protocol.MAX_CASCADE_TIERS)
                val grouped = mutableMapOf<Int, MutableList<Pair<Int, CascadeTier>>>()
                for (i in 0 until tierRows.length()) {
                    val fields = tierRows.getString(i).split(',')
                    val parsed = StrategySegment.parseCascadeProtocol(fields)
                    grouped.getOrPut(parsed.first) { mutableListOf() }.add(parsed.second to parsed.third)
                }
                grouped.forEach { (parent, tiers) ->
                    require(parent in result.indices)
                    tiers.sortedBy { it.first }.forEachIndexed { expected, pair ->
                        require(pair.first == expected) { "本地级联子策略序号不连续" }
                        result[parent].cascadeTiers += pair.second
                    }
                }
                result.forEach { segment ->
                    require(segment.mode != "CHM" || segment.bankId == 65535 || segment.bankId in validIds) {
                        "本地开关角模型 ID ${segment.bankId} 不存在于当前 poly_model"
                    }
                }
                validateStrategyRanges(result, if (group == "A") "加速" else "减速", validIds)
                return result
            }
            val a = decodeGroup("A")
            val same = root.optBoolean("same", false)
            val d = if (same) a.map { it.deepCopy() }.toMutableList() else decodeGroup("D")
            accelSegments = a
            decelSegments = d
            sameAccelDecel = same
            appendLog("已从本机恢复策略配置：A=${a.size} 段，D=${d.size} 段，A/D 相同=$same")
        }.onFailure {
            appendLog("WARN 本机策略配置无效，使用 poly_model 动态默认策略：${it.message}")
            preferences().edit().remove("strategy_profile").apply()
        }
    }

    private fun buildVehiclePage(): View {
        val page = sectionPage()
        page.addView(section("列车速度模型"))
        page.addView(label("基波频率根据电机极数、转差率、齿轮齿数比和车轮直径换算列车速度；该斜率同时用于级位频率变化率与等效加速度的双向换算。", 12f), matchWrap())
        val defaults = mapOf("pole" to 4.0, "slip" to 3.0, "drive" to 16.0, "driven" to 96.0, "wheel" to 0.86)
        val keys = listOf("pole", "slip", "drive", "driven", "wheel")
        val labels = listOf("电机极数", "转差率 %", "主动齿轮齿数", "从动齿轮齿数", "车轮直径 m")
        keys.forEachIndexed { i, key ->
            val prefValue = preferences().getFloat("speed_$key", defaults.getValue(key).toFloat()).toString()
            val row = hrow()
            row.addView(label(labels[i], 13f), LinearLayout.LayoutParams(0, dp(48), 1.1f))
            val e = edit(labels[i], prefValue, numericInput())
            speedFields[key] = e
            row.addView(e, LinearLayout.LayoutParams(0, dp(48), 1f))
            page.addView(row, matchWrap())
        }
        page.addView(button("应用 / 保存速度模型") {
            runCatching {
                speedModel(0.0)
                keys.forEach { preferences().edit().putFloat("speed_$it", speedFields.getValue(it).number(it).toFloat()).apply() }
                currentSpeedKmh = speedModel(currentFrequencyHz)
                updateLiveLabels(); toast("速度模型已保存")
            }
                .onFailure { toast("速度模型无效：${it.message}") }
        }, matchWrap())

        page.addView(section("16 级位频率变化率 / 等效加速度"))
        page.addView(label("任一频率变化率 Hz/s 或等效加速度 m/s² 均可编辑；另一列自动按当前列车速度模型换算。滑行级位不改变基波频率，而是控制调制比斜坡。", 12f), matchWrap())
        val header = hrow()
        header.addView(label("级位", 12f, true), LinearLayout.LayoutParams(0, dp(38), 1.0f))
        header.addView(label("频率变化率 Hz/s", 12f, true), LinearLayout.LayoutParams(0, dp(38), 1.3f))
        header.addView(label("等效加速度 m/s²", 12f, true), LinearLayout.LayoutParams(0, dp(38), 1.3f))
        page.addView(header, matchWrap())
        notchRateEdits.clear(); notchAccelEdits.clear()
        for (n in 0..15) {
            val rate = preferences().getFloat("notch_rate_$n", defaultNotchRates[n].toFloat()).toDouble()
            val row = hrow()
            row.addView(label("$n ${notchLabels[n]}", 12f, n == currentNotch), LinearLayout.LayoutParams(0, dp(44), 1.0f))
            val rateEdit = edit("Hz/s", "%.3f".format(Locale.US, rate), numericInput())
            val accelEdit = edit("m/s²", "%.4f".format(Locale.US, rate * speedSlope() / 3.6), numericInput())
            if (n == 9) { rateEdit.isEnabled = false; accelEdit.isEnabled = false }
            row.addView(rateEdit, LinearLayout.LayoutParams(0, dp(44), 1.3f))
            row.addView(accelEdit, LinearLayout.LayoutParams(0, dp(44), 1.3f))
            page.addView(row, matchWrap())
            notchRateEdits += rateEdit; notchAccelEdits += accelEdit
            installRateAccelSync(n, rateEdit, accelEdit)
        }
        page.addView(button("应用并保存全部级位参数") { saveNotchRates() }, matchWrap())
        page.addView(section("滑行挡调制比斜坡"))
        val down = edit("调制比下降速度 /s", preferences().getString("ratio_down", "0.500") ?: "0.500", numericInput())
        val up = edit("离开滑行后的恢复速度 /s", preferences().getString("ratio_up", "0.250") ?: "0.250", numericInput())
        page.addView(down, matchWrap()); page.addView(up, matchWrap())
        page.addView(button("应用滑行调制比斜坡") {
            val downX = runCatching { scale(down.number("调制比下降速度"), 1000, "滑行下降速度") }
                .getOrElse { toast("下降速度无效：${it.message}"); return@button }
            val upX = runCatching { scale(up.number("调制比恢复速度"), 1000, "滑行恢复速度") }
                .getOrElse { toast("恢复速度无效：${it.message}"); return@button }
            if (downX !in 1..5000 || upX !in 1..5000) { toast("范围必须为 0.001～5.000 /s"); return@button }
            runIo {
                commandOk("RATIO,RATE,$downX,$upX", "OK,RATIO,RATE,$downX,$upX")
                preferences().edit().putString("ratio_down", "%.3f".format(Locale.US, downX / 1000.0))
                    .putString("ratio_up", "%.3f".format(Locale.US, upX / 1000.0)).apply()
                toast("滑行斜坡参数已应用")
            }
        }, matchWrap())
        return page
    }

    private fun buildHardwarePage(): View {
        val page = sectionPage()
        page.addView(section("TIM1 死区时间"))
        val deadtime = edit("死区时间 μs", preferences().getString("deadtime_us", "0.667") ?: "0.667", numericInput())
        page.addView(deadtime, matchWrap())
        val dtRow = hrow()
        dtRow.addView(button("应用死区") {
            val requested = runCatching { deadtime.number("死区时间") }.getOrElse { toast("死区时间无效：${it.message}"); return@button }
            val (dtg, predicted) = runCatching { C8Protocol.usToDtg(requested) }.getOrElse { toast("死区时间无效：${it.message}"); return@button }
            runIo {
                val reply = sendAndWait("DEADTIME,SET,$dtg", 2500) { it.startsWith("OK,DEADTIME,") }
                val f = reply.split(','); require(f.size == 4) { "死区应答格式错误：$reply" }
                val actual = f[3].toLong() / 1000.0
                preferences().edit().putString("deadtime_us", "%.3f".format(Locale.US, actual)).apply()
                runOnUiThread { deadtime.setText("%.3f".format(Locale.US, actual)) }
                appendLog("死区已设置：DTG=${f[2]}，实际 ${actual} μs，公式预估 ${predicted} μs")
            }
        }, weighted())
        dtRow.addView(button("读取死区") {
            runIo {
                val reply = sendAndWait("DEADTIME,GET", 2000) { it.startsWith("DEADTIME,") }
                val f = reply.split(','); require(f.size == 3)
                val actual = f[2].toLong() / 1000.0
                preferences().edit().putString("deadtime_us", "%.3f".format(Locale.US, actual)).apply()
                runOnUiThread { deadtime.setText("%.3f".format(Locale.US, actual)) }
            }
        }, weighted())
        page.addView(dtRow, matchWrap())

        page.addView(section("实时遥测 / VOFA+"))
        val interval = edit("遥测周期 ms (1～1000)", preferences().getInt("telemetry_ms", 10).toString(), InputType.TYPE_CLASS_NUMBER)
        page.addView(interval, matchWrap())
        val udpHost = edit("VOFA+ 电脑 IP（可选）", preferences().getString("udp_host", "192.168.1.100") ?: "192.168.1.100", InputType.TYPE_CLASS_TEXT)
        val udpPort = edit("UDP 端口", preferences().getInt("udp_port", 1347).toString(), InputType.TYPE_CLASS_NUMBER)
        page.addView(udpHost, matchWrap()); page.addView(udpPort, matchWrap())
        val udpRow = hrow()
        udpRow.addView(button("启动遥测 / UDP 转发") {
            preferences().edit().putString("udp_host", udpHost.text.toString()).putInt("udp_port", udpPort.text.toString().toIntOrNull() ?: 1347).apply()
            startTelemetry(interval, udpHost.text.toString(), udpPort.text.toString().toIntOrNull() ?: 1347)
        }, weighted())
        udpRow.addView(button("停止遥测") { stopTelemetry() }, weighted())
        page.addView(udpRow, matchWrap())
        page.addView(label("VOFA+ 使用 FireWater 格式，通过 UDP 发往指定电脑 IP:1347；如不需要电脑转发，可只启动串口遥测。", 12f), matchWrap())

        page.addView(section("双上位机桥接（与 PC 同时连接）"))
        page.addView(label(
            "PC 上位机持有 COM 口并监听 TCP 1348；本机连接后使用同一套 ASCII 协议。"
                + "两端下发的指令与固件应答互相可见，PC 端仍会继续向 VOFA+ 转发遥测。", 12f), matchWrap())
        val bridgeHost = edit("PC 电脑 IP", preferences().getString("bridge_host", "192.168.1.100") ?: "192.168.1.100", InputType.TYPE_CLASS_TEXT)
        val bridgePort = edit("桥接端口", (preferences().getInt("bridge_port", 1348)).toString(), InputType.TYPE_CLASS_NUMBER)
        page.addView(bridgeHost, matchWrap()); page.addView(bridgePort, matchWrap())
        page.addView(button("连接 / 重连 PC 桥接") {
            val host = bridgeHost.text.toString().trim()
            val port = bridgePort.text.toString().toIntOrNull() ?: 1348
            if (host.isEmpty() || port !in 1..65535) { toast("请填写有效的 PC IP 与端口"); return@button }
            // 连接动作本身必须在未连接时可用：runIo() 要求 already-connected，
            // 用它包住 connectBridge 会让这个按钮直接被拦截。
            runConnect { connectBridge(host, port, automatic = false) }
        }, matchWrap())

        page.addView(section("串口连接选项 / 波特率切换"))
        page.addView(label("顶部波特率选择框用于设定连接速率。连接状态下可应用 BAUD 命令切换 STM32 USART2；JDY-31 / HC-05 的模块 UART 速率也必须预先配置为相同数值。", 12f), matchWrap())
        page.addView(button("应用当前选择的波特率 / 切换已连接链路") { applySelectedBaudrate() }, matchWrap())
        val rememberBaud = CheckBox(this).apply {
            text = "记住蓝牙 / USB 串口波特率"
            isChecked = preferences().getBoolean("remember_baud", true)
        }
        page.addView(rememberBaud, matchWrap())
        val autoReconnect = CheckBox(this).apply {
            text = "蓝牙 SPP 意外断开后自动重连（JDY-31 / HC-05）"
            isChecked = preferences().getBoolean("auto_reconnect", true)
        }
        page.addView(autoReconnect, matchWrap())
        val reconnectDelay = edit("蓝牙自动重连间隔 1～60 秒", preferences().getInt("reconnect_delay_s", 3).toString(), InputType.TYPE_CLASS_NUMBER)
        page.addView(reconnectDelay, matchWrap())
        val helloRetries = edit("HELLO 握手重试次数 1～20", preferences().getInt("hello_retry_count", 12).toString(), InputType.TYPE_CLASS_NUMBER)
        val helloInterval = edit("握手重试间隔 ms 50～5000", preferences().getInt("hello_retry_interval_ms", 180).toString(), InputType.TYPE_CLASS_NUMBER)
        page.addView(helloRetries, matchWrap()); page.addView(helloInterval, matchWrap())
        page.addView(button("保存连接设置") {
            val delay = reconnectDelay.text.toString().toIntOrNull()?.takeIf { it in 1..60 }
            val retries = helloRetries.text.toString().toIntOrNull()?.takeIf { it in 1..20 }
            val intervalMs = helloInterval.text.toString().toIntOrNull()?.takeIf { it in 50..5000 }
            if (delay == null || retries == null || intervalMs == null) {
                toast("重连间隔需 1～60 秒；握手次数 1～20；握手间隔 50～5000 ms")
                return@button
            }
            preferences().edit().putBoolean("remember_baud", rememberBaud.isChecked)
                .putBoolean("auto_reconnect", autoReconnect.isChecked)
                .putInt("reconnect_delay_s", delay)
                .putInt("hello_retry_count", retries)
                .putInt("hello_retry_interval_ms", intervalMs)
                .putInt("baud", baudSpinner.selectedItem.toString().toIntOrNull() ?: 115200).apply()
            toast("连接设置已保存")
        }, matchWrap())
        return page
    }

    private fun buildLogPage(): View {
        val page = sectionPage()
        page.addView(section("完整通信收发日志"))
        val controls = hrow()
        controls.addView(button("清空日志") { synchronized(logLines) { logLines.clear() }; logText?.text = "" }, weighted())
        controls.addView(button("查询状态") { runIo { sendLine("STATE,GET") } }, weighted())
        controls.addView(button("读取策略目录") { runIo { sendLine("STRATEGY,CATALOG") } }, weighted())
        page.addView(controls, matchWrap())
        val view = TextView(this).apply {
            textSize = 11f; typeface = Typeface.MONOSPACE; setTextIsSelectable(true)
            setPadding(dp(8), dp(8), dp(8), dp(8)); setBackgroundColor(0xFFF1F3F5.toInt())
        }
        logText = view
        page.addView(view, LinearLayout.LayoutParams.MATCH_PARENT.let { LinearLayout.LayoutParams(it, dp(640)) })
        refreshLogText()
        return page
    }

    private fun installRateAccelSync(notch: Int, rate: EditText, accel: EditText) {
        var changing = false
        rate.addTextChangedListener(object : android.text.TextWatcher {
            override fun beforeTextChanged(s: CharSequence?, start: Int, count: Int, after: Int) = Unit
            override fun onTextChanged(s: CharSequence?, start: Int, before: Int, count: Int) = Unit
            override fun afterTextChanged(s: android.text.Editable?) {
                if (changing) return
                val value = s?.toString()?.toDoubleOrNull() ?: return
                val slope = runCatching { speedSlope() }.getOrNull() ?: return
                if (!slope.isFinite() || slope <= 0.0) return
                changing = true
                accel.setText("%.4f".format(Locale.US, value * slope / 3.6))
                changing = false
            }
        })
        accel.addTextChangedListener(object : android.text.TextWatcher {
            override fun beforeTextChanged(s: CharSequence?, start: Int, count: Int, after: Int) = Unit
            override fun onTextChanged(s: CharSequence?, start: Int, before: Int, count: Int) = Unit
            override fun afterTextChanged(s: android.text.Editable?) {
                if (changing) return
                val value = s?.toString()?.toDoubleOrNull() ?: return
                val slope = runCatching { speedSlope() }.getOrNull() ?: return
                if (!slope.isFinite() || slope <= 0.0) return
                changing = true
                rate.setText("%.3f".format(Locale.US, value * 3.6 / slope))
                changing = false
            }
        })
    }

    private fun saveNotchRates() {
        try {
            val rates = (0..15).map { n ->
                val value = if (n == 9) 0.0 else notchRateEdits[n].number("${notchLabels[n]} 频率变化率")
                require(value.isFinite() && abs(value) <= 2000.0) { "${notchLabels[n]} 频率变化率必须在 ±2000 Hz/s" }
                value
            }
            val editor = preferences().edit()
            rates.forEachIndexed { n, value -> editor.putFloat("notch_rate_$n", value.toFloat()) }
            editor.apply()
            if (connected) {
                val selectedRate = rates[currentNotch]
                runIo {
                    val rateX10 = (selectedRate * 10.0).roundToInt()
                    val coast = if (currentNotch == 9) 1 else 0
                    commandOk("RATIO,COAST,$coast", "OK,RATIO,COAST,$coast")
                    commandOk("FREQ,RATE,$rateX10", "OK,FREQ,RATE,$rateX10")
                    toast("16 级位参数已保存并应用")
                }
            } else toast("16 级位参数已保存；连接后选择级位即可应用")
        } catch (error: Exception) { toast("级位参数无效：${error.message}") }
    }

    private fun speedModel(frequencyHz: Double): Double {
        // Telemetry parsing runs on the serial reader thread. Never touch Android views there.
        val onUiThread = Looper.myLooper() == Looper.getMainLooper()
        fun value(key: String, default: Double): Double {
            val fromView = if (onUiThread) speedFields[key]?.text?.toString()?.toDoubleOrNull() else null
            return fromView ?: preferences().getFloat("speed_$key", default.toFloat()).toDouble()
        }
        val poles = value("pole", 4.0).roundToInt()
        val slip = value("slip", 3.0)
        val drive = value("drive", 16.0).roundToInt()
        val driven = value("driven", 96.0).roundToInt()
        val wheel = value("wheel", 0.86)
        return C8Protocol.estimateTrainSpeedKmh(frequencyHz, poles, slip, drive, driven, wheel)
    }

    private fun speedSlope(): Double = speedModel(1.0)

    private fun applyNotch(notch: Int) {
        currentNotch = notch.coerceIn(0, 15)
        preferences().edit().putInt("notch", currentNotch).apply()
        runOnUiThread { updateLiveLabels() }
        runIo {
            val rateHzS = if (currentNotch == 9) 0.0 else preferences().getFloat("notch_rate_$currentNotch", defaultNotchRates[currentNotch].toFloat()).toDouble()
            require(rateHzS.isFinite() && abs(rateHzS) <= 2000.0)
            val rateX10 = (rateHzS * 10.0).roundToInt()
            val coast = if (currentNotch == 9) 1 else 0
            commandOk("RATIO,COAST,$coast", "OK,RATIO,COAST,$coast")
            commandOk("FREQ,RATE,$rateX10", "OK,FREQ,RATE,$rateX10")
            runOnUiThread { appendLog("级位 ${currentNotch} ${notchLabels[currentNotch]}：频率变化率 ${rateHzS} Hz/s；滑行=${coast == 1}") }
        }
    }

    private fun setFrequency(field: EditText) {
        val hz = runCatching { field.number("基波频率") }.getOrElse { toast("频率无效：${it.message}"); return }
        if (hz !in 0.0..20_000.0) { toast("基波频率范围为 0～20000 Hz"); return }
        runIo {
            val raw = (hz * C8Protocol.SCALE_FREQ).roundToInt()
            val reply = sendAndWait("FREQ,SET,$raw", 2000) { it.startsWith("OK,FREQ,SET,") || it.startsWith("FREQ,") }
            if (reply.startsWith("ERR")) throw IOException(reply)
            currentFrequencyHz = raw / 10.0
            runOnUiThread { frequencyUpdate(field, currentFrequencyHz); updateLiveLabels() }
        }
    }

    private fun frequencyUpdate(field: EditText, value: Double) { if (!field.hasFocus()) field.setText("%.1f".format(Locale.US, value)) }

    private fun readGain(field: EditText) = runIo {
        val reply = sendAndWait("GAIN,GET", 2000) { it.startsWith("GAIN,") }
        val raw = reply.split(',').getOrNull(1)?.toIntOrNull() ?: 100
        lastAppliedGainRaw = raw
        currentGain = (raw / 100.0).coerceIn(0.0, 2.0)
        runOnUiThread {
            updatingGainUi = true
            field.setText("%.2f".format(Locale.US, currentGain))
            updatingGainUi = false
            updateLiveLabels()
        }
    }

    private fun queryDirection() = runIo {
        val reply = sendAndWait("DIR,GET", 1500) { it.startsWith("DIR,") }
        currentDirection = reply.substringAfter(',').toIntOrNull() ?: 0
        runOnUiThread { toast(if (currentDirection == 0) "当前前进方向 U-V-W" else "当前反转方向 U-W-V") }
    }

    private fun changeDirection(direction: Int) = runIo {
        val freqReply = sendAndWait("FREQ,GET", 1500) { it.startsWith("FREQ,") }
        val freqRaw = freqReply.substringAfter(',').toIntOrNull() ?: 0
        require(freqRaw == 0) { "必须先停止基波输出（当前 ${freqRaw / 10.0} Hz）才能改变方向" }
        commandOk("FREQ,RATE,0", "OK,FREQ,RATE,0")
        commandOk("DIR,SET,$direction", "OK,DIR,SET,$direction")
        currentDirection = direction
        runOnUiThread { updateLiveLabels() }
        toast(if (direction == 0) "已设为前进 U-V-W" else "已设为反转 U-W-V")
    }

    // ---------------------------------------------------------------------
    // Bluetooth SPP / USB-serial transport and protocol dispatcher
    // ---------------------------------------------------------------------
    private fun preferences() = getSharedPreferences("c8t6_android_upper_computer", MODE_PRIVATE)
    private fun hasBluetoothPermission(): Boolean = Build.VERSION.SDK_INT < Build.VERSION_CODES.S ||
        checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) == PackageManager.PERMISSION_GRANTED

    private fun refreshPairedDevicesWithPermission() {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S && !hasBluetoothPermission()) {
            requestPermissions(arrayOf(Manifest.permission.BLUETOOTH_CONNECT), permissionRequest)
            return
        }
        refreshPairedDevices()
    }

    @Suppress("MissingPermission")
    private fun refreshPairedDevices() {
        val bt = bluetoothAdapter
        if (bt == null) { toast("此 Android 设备没有蓝牙适配器"); return }
        if (!bt.isEnabled) {
            @Suppress("DEPRECATION")
            startActivityForResult(Intent(BluetoothAdapter.ACTION_REQUEST_ENABLE), bluetoothEnableRequest)
            return
        }
        try {
            pairedDevices.clear()
            pairedDevices.addAll(bt.bondedDevices.sortedBy { it.name ?: it.address })
            val labels = pairedDevices.map { "${it.name ?: "Bluetooth"} (${it.address})" }.ifEmpty { listOf("没有已配对设备") }
            deviceSpinner.adapter = adapterFor(labels)
            appendLog("蓝牙已配对设备：${pairedDevices.size} 个")
        } catch (error: SecurityException) { toast("缺少蓝牙连接权限：${error.message}") }
    }

    private fun toggleBluetoothConnection() {
        if (connected) { disconnectTransport("用户主动断开"); return }
        if (!hasBluetoothPermission()) { refreshPairedDevicesWithPermission(); return }
        val idx = deviceSpinner.selectedItemPosition
        if (idx !in pairedDevices.indices) { toast("请先在 Android 蓝牙设置中配对 JDY-31 或 HC-05"); return }
        val device = pairedDevices[idx]
        val baud = selectedBaud()
        rememberedBluetoothDevice = device
        rememberedBluetoothBaud = baud
        suppressAutoReconnect = false
        if (preferences().getBoolean("remember_baud", true)) preferences().edit().putInt("baud", baud).apply()
        connectBluetoothDevice(device, baud, automatic = false)
    }

    @Suppress("MissingPermission")
    private fun connectBluetoothDevice(device: BluetoothDevice, baud: Int, automatic: Boolean) {
        if (connected || activityClosing || suppressAutoReconnect && automatic) return
        reconnectTask?.let { mainHandler.removeCallbacks(it) }
        reconnectTask = null
        responseLines.clear(); decoder.reset(); helloReady = false
        mainHandler.post {
            connectButton.isEnabled = false
            connectButton.text = if (automatic) "正在重连…" else "正在连接…"
            statusText.text = "正在建立蓝牙 SPP：${device.name ?: device.address} …"
        }
        thread(name = if (automatic) "C8T6-Bluetooth-Reconnect" else "C8T6-Bluetooth-SPP") {
            var candidate: BluetoothSocket? = null
            try {
                try {
                    candidate = device.createRfcommSocketToServiceRecord(sppUuid)
                    candidate.connect()
                } catch (first: IOException) {
                    runCatching { candidate?.close() }
                    candidate = device.createInsecureRfcommSocketToServiceRecord(sppUuid)
                    candidate.connect()
                }
                socket = candidate
                connected = true
                activeTransport = "BLUETOOTH"
                readerRunning = true
                startBluetoothReader(candidate!!)
                startReverseBridge()
                handshakeAndInitialize("${device.name ?: device.address} SPP / 模块 UART 波特率需为 $baud")
                if (connected) appendLog(if (automatic) "蓝牙自动重连成功" else "蓝牙 SPP 已连接")
            } catch (error: Exception) {
                runCatching { candidate?.close() }
                socket = null; connected = false; readerRunning = false; activeTransport = null
                mainHandler.post { connectionFailed(error) }
                if (automatic) scheduleBluetoothReconnect(error.message ?: "重连失败")
            }
        }
    }

    private fun scheduleBluetoothReconnect(reason: String) {
        val device = rememberedBluetoothDevice ?: return
        if (activityClosing || suppressAutoReconnect ||
            !preferences().getBoolean("auto_reconnect", true)) return
        val delaySeconds = preferences().getInt("reconnect_delay_s", 3).coerceIn(1, 60)
        reconnectTask?.let { mainHandler.removeCallbacks(it) }
        val task = Runnable {
            reconnectTask = null
            if (activityClosing || connected || suppressAutoReconnect ||
                !preferences().getBoolean("auto_reconnect", true)) return@Runnable
            if (!hasBluetoothPermission()) {
                statusText.text = "自动重连需要蓝牙连接权限；请重新授权"
                connectButton.isEnabled = true
                return@Runnable
            }
            appendLog("尝试重新连接蓝牙设备：${device.name ?: device.address}")
            connectBluetoothDevice(device, rememberedBluetoothBaud, automatic = true)
        }
        reconnectTask = task
        mainHandler.postDelayed(task, delaySeconds * 1000L)
        mainHandler.post {
            statusText.text = "蓝牙中断：$reason；${delaySeconds} 秒后自动重连"
            connectButton.text = "等待重连…"
            connectButton.isEnabled = true
        }
    }

    /** PC 桥接断开后的自动重连：复用已保存的 IP/端口，与蓝牙重连同一个开关。 */
    private fun scheduleBridgeReconnect(reason: String) {
        if (activityClosing || suppressAutoReconnect ||
            !preferences().getBoolean("auto_reconnect", true)) return
        val host = preferences().getString("bridge_host", null) ?: return
        val port = preferences().getInt("bridge_port", 1348)
        val delaySeconds = preferences().getInt("reconnect_delay_s", 3).coerceIn(1, 60)
        reconnectTask?.let { mainHandler.removeCallbacks(it) }
        val task = Runnable {
            reconnectTask = null
            if (activityClosing || connected || suppressAutoReconnect ||
                !preferences().getBoolean("auto_reconnect", true)) return@Runnable
            appendLog("尝试重新连接 PC 桥接：$host:$port")
            connectBridge(host, port, automatic = true)
        }
        reconnectTask = task
        mainHandler.postDelayed(task, delaySeconds * 1000L)
        mainHandler.post {
            statusText.text = "PC 桥接中断：$reason；${delaySeconds} 秒后自动重连"
            connectButton.text = "等待重连…"
            connectButton.isEnabled = true
        }
    }

    /** Feed one raw serial chunk to the local decoder and to reverse-bridge clients. */
    private fun onSerialBytes(data: ByteArray, size: Int) {
        if (size <= 0) return
        decoder.feed(data, size, ::handleProtocolLine, ::handleWavePacket)
        reverseBridge?.broadcast(data.copyOfRange(0, size))
    }

    /** Write raw bytes to the currently owned physical serial (never the bridge). */
    private fun writePhysicalSerial(data: ByteArray) {
        synchronized(writeLock) {
            val bt = socket
            when {
                bt != null -> { bt.outputStream.write(data); bt.outputStream.flush() }
                else -> (usbPort ?: throw IOException("本机未持有串口")).write(data, 1500)
            }
        }
    }

    private fun startBluetoothReader(activeSocket: BluetoothSocket) {
        thread(name = "C8T6-Bluetooth-RX") {
            val buffer = ByteArray(1024)
            try {
                val input = activeSocket.inputStream
                while (readerRunning && activeSocket.isConnected) {
                    val n = input.read(buffer)
                    if (n < 0) break
                    onSerialBytes(buffer, n)
                }
                if (readerRunning) onTransportLost(IOException("蓝牙 SPP 串口关闭"))
            } catch (error: Exception) { if (readerRunning) onTransportLost(error) }
        }
    }

    // 反向桥接传输：本机持有串口，PC 作为 TCP 客户端共享参数（原始字节转发）。
    private fun startReverseBridge() {
        if (reverseBridge?.isRunning == true) return
        val server = ReverseBridgeServer(
            port = reverseBridgePort,
            log = { appendLog(it) },
            writeSerial = { writePhysicalSerial(it) },
            isSerialLive = { connected && activeTransport != "BRIDGE" }
        )
        reverseBridge = server
        server.start()
    }

    private fun stopReverseBridge() {
        reverseBridge?.stop()
        reverseBridge = null
    }

    // PC 桥接传输：PC 持有串口，本机通过 TCP 使用完全相同的 ASCII 协议。
    private fun connectBridge(host: String, port: Int, automatic: Boolean) {
        if (connected || activityClosing) return
        reconnectTask?.let { mainHandler.removeCallbacks(it) }
        reconnectTask = null
        responseLines.clear(); decoder.reset(); helloReady = false
        preferences().edit().putString("bridge_host", host).putInt("bridge_port", port).apply()
        mainHandler.post {
            connectButton.isEnabled = false
            connectButton.text = if (automatic) "正在重连…" else "正在连接…"
            statusText.text = "正在连接 PC 桥接：$host:$port …"
        }
        thread(name = if (automatic) "C8T6-Bridge-Reconnect" else "C8T6-Bridge") {
            var candidate: Socket? = null
            try {
                candidate = Socket()
                candidate.tcpNoDelay = true
                candidate.soTimeout = 5000
                candidate.connect(InetSocketAddress(host, port), 5000)
                bridgeSocket = candidate
                bridgeOutput = candidate.getOutputStream()
                connected = true
                activeTransport = "BRIDGE"
                readerRunning = true
                startBridgeReader(candidate)
                handshakeAndInitialize("PC 桥接 $host:$port")
                appendLog(if (automatic) "PC 桥接自动重连成功" else "PC 桥接已连接")
            } catch (error: Exception) {
                runCatching { candidate?.close() }
                bridgeSocket = null; bridgeOutput = null
                connected = false; readerRunning = false; activeTransport = null
                mainHandler.post { connectionFailed(error) }
            }
        }
    }

    private fun startBridgeReader(sock: Socket) {
        thread(name = "C8T6-Bridge-RX") {
            val buffer = ByteArray(4096)
            val textBuffer = StringBuilder()
            try {
                val input = sock.getInputStream()
                while (readerRunning && !sock.isClosed) {
                    val n = input.read(buffer)
                    if (n < 0) break
                    textBuffer.append(String(buffer, 0, n, StandardCharsets.US_ASCII))
                    var newline = textBuffer.indexOf('\n')
                    while (newline >= 0) {
                        val line = textBuffer.substring(0, newline).trim().trim('\r')
                        textBuffer.delete(0, newline + 1)
                        if (line.isNotEmpty()) {
                        if (line.startsWith("@BIN,")) {
                            // PC mirrors binary CAPTURE,STREAM frames as base64
                            // because a TCP line cannot carry raw 0xA5 5A bytes.
                            // Decode back to the exact frame before feeding the
                            // same stream decoder used by the direct serial path.
                            try {
                                val raw = android.util.Base64.decode(
                                    line.substring(5), android.util.Base64.DEFAULT)
                                decoder.feed(raw, raw.size, ::handleProtocolLine, ::handleWavePacket)
                            } catch (error: Exception) {
                                appendLog("波形桥接帧解码失败：${error.message}")
                            }
                        } else if (line.startsWith("@PC,")) {
                            appendLog("PC  ${line.removePrefix("@PC,")}")
                        } else if (line.startsWith("@PEER,")) {
                                appendLog("对端  ${line.removePrefix("@PEER,")}")
                            } else {
                                val bytes = (line + "\n").toByteArray(StandardCharsets.US_ASCII)
                                decoder.feed(bytes, bytes.size, ::handleProtocolLine, ::handleWavePacket)
                            }
                        }
                        newline = textBuffer.indexOf('\n')
                    }
                }
                if (readerRunning) onTransportLost(IOException("PC 桥接已断开"))
            } catch (error: Exception) {
                if (readerRunning) onTransportLost(error)
            }
        }
    }

    private fun registerUsbReceiver() {
        if (usbReceiverRegistered) return
        val filter = IntentFilter(usbPermissionAction)
        if (Build.VERSION.SDK_INT >= 33) {
            registerReceiver(usbPermissionReceiver, filter, Context.RECEIVER_NOT_EXPORTED)
        } else {
            @Suppress("DEPRECATION")
            registerReceiver(usbPermissionReceiver, filter)
        }
        usbReceiverRegistered = true
    }

    @Suppress("DEPRECATION")
    private fun usbDeviceFromIntent(intent: Intent): UsbDevice? = if (Build.VERSION.SDK_INT >= 33)
        intent.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
    else intent.getParcelableExtra(UsbManager.EXTRA_DEVICE) as? UsbDevice

    private fun connectUsb() {
        if (connected) { toast("请先断开当前连接"); return }
        try {
            val drivers = UsbSerialProber.getDefaultProber().findAllDrivers(usbManager)
            if (drivers.isEmpty()) { toast("未发现 USB 串口；检查 OTG 线和 CH340 供电"); return }
            val driver = drivers.firstOrNull { it.device.vendorId == 0x1A86 } ?: drivers.first()
            if (!usbManager.hasPermission(driver.device)) {
                val usbPendingFlags = PendingIntent.FLAG_UPDATE_CURRENT or
                    if (Build.VERSION.SDK_INT >= 31) PendingIntent.FLAG_MUTABLE else 0
                val pending = PendingIntent.getBroadcast(this, 0, Intent(usbPermissionAction).setPackage(packageName), usbPendingFlags)
                usbManager.requestPermission(driver.device, pending)
                statusText.text = "等待 USB 串口设备授权…"
            } else openUsbDevice(driver.device, selectedBaud())
        } catch (error: Exception) { toast("扫描 USB 串口失败：${error.message}") }
    }

    private fun openUsbDevice(device: UsbDevice, baud: Int) {
        thread(name = "C8T6-USB-Serial") {
            try {
                val driver = UsbSerialProber.getDefaultProber().findAllDrivers(usbManager)
                    .firstOrNull { it.device.deviceId == device.deviceId } ?: throw IOException("USB 串口驱动不存在")
                val connection = usbManager.openDevice(device) ?: throw IOException("无法打开 USB 设备")
                val port = driver.ports.firstOrNull() ?: throw IOException("USB 串口无可用端口")
                try {
                    port.open(connection)
                    port.setParameters(baud, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
                } catch (error: Exception) { runCatching { port.close() }; connection.close(); throw error }
                responseLines.clear(); decoder.reset(); helloReady = false
                usbConnection = connection; usbPort = port; activeUsbDevice = device; connected = true; activeTransport = "USB"
                val manager = SerialInputOutputManager(port, object : SerialInputOutputManager.Listener {
                    override fun onNewData(data: ByteArray) { onSerialBytes(data, data.size) }
                    override fun onRunError(error: Exception) { if (connected) onTransportLost(error) }
                })
                usbIoManager = manager; manager.start()
                startReverseBridge()
                handshakeAndInitialize("CH340 USB-OTG ${device.vendorId.toString(16)}:${device.productId.toString(16)} @ $baud")
            } catch (error: Exception) { onTransportLost(error) }
        }
    }

    private fun selectedBaud(): Int = baudSpinner.selectedItem?.toString()?.toIntOrNull() ?: 115200

    /**
     * JDY-31 module UART baud codes (per the JDY-31 AT command set).
     * Rates 9600..115200 share the same code across firmware variants. Rates
     * above 115200 have contradictory firmware mappings (code 9 = 128000 vs
     * 460800) and are excluded for the Bluetooth path; USB/CH340 is direct and
     * can use the higher MCU-supported rates.
     */
    private fun jdy31BaudCode(rate: Int): Int? = when (rate) {
        9600 -> 4
        19200 -> 5
        38400 -> 6
        57600 -> 7
        115200 -> 8
        else -> null
    }

    /**
     * Re-train the JDY-31 module's own UART baud so it keeps matching the MCU
     * after a switch. Best-effort: if the module is in transparent mode and
     * forwards this to the MCU it is ignored there; the end-to-end HELLO
     * handshake is the real verification of success.
     */
    private fun sendJdy31BaudCommand(rate: Int) {
        val code = jdy31BaudCode(rate)
            ?: throw IOException("JDY-31 模块 UART 仅支持 9600/19200/38400/57600/115200；目标 $rate 不可用（USB/CH340 直连可支持更高波特率）")
        sendLine("AT+BAUD$code")
        appendLog("已向 JDY-31 发送 AT+BAUD$code（模块 UART 目标 $rate）")
        Thread.sleep(120L)
    }

    /**
     * Query the JDY-31 module's current UART baud by sending the AT query form
     * and reading the `+BAUD=<rate>` echo. Returns null if the module does not
     * answer (e.g. it is forwarding AT to the MCU in transparent mode).
     */
    private fun queryJdy31Baud(): Int? {
        sendLine("AT+BAUD")
        appendLog("已向 JDY-31 发送 AT+BAUD 查询")
        val deadline = SystemClock.elapsedRealtime() + 800L
        while (SystemClock.elapsedRealtime() < deadline) {
            val line = responseLines.poll(100, java.util.concurrent.TimeUnit.MILLISECONDS) ?: continue
            val m = Regex("""\+BAUD=(\d+)""").find(line)
            if (m != null) return m.groupValues[1].toIntOrNull()
        }
        return null
    }

    /** Apply the MCU BAUD command and reopen the same physical transport at the new rate. */
    private fun applySelectedBaudrate() {
        val target = selectedBaud()
        if (target !in C8Protocol.BAUD_RATES) { toast("不支持的波特率：$target"); return }
        if (!connected) {
            preferences().edit().putInt("baud", target).apply()
            rememberedBluetoothBaud = target
            toast("波特率已保存；下次连接时使用 $target")
            return
        }
        val transport = activeTransport
        if (transport == "BRIDGE") {
            toast("PC 桥接模式下波特率由 PC 端管理，请在 PC 上位机切换")
            return
        }
        val btDevice = rememberedBluetoothDevice
        val usbDevice = activeUsbDevice
        if (transport == "BLUETOOTH" && btDevice == null) { toast("无法识别当前蓝牙设备，请断开后重新连接"); return }
        if (transport == "USB" && usbDevice == null) { toast("无法识别当前 USB 设备，请断开后重新连接"); return }
        runIo {
            val previous = preferences().getInt("baud", 115200).takeIf { it in C8Protocol.BAUD_RATES } ?: 115200
            if (target == previous) { toast("当前链路已经是 $target"); return@runIo }
            // Stop binary/asynchronous streams before changing UART speed.
            runCatching { sendAndWait("CAPTURE,STREAM,STOP", 500) { it.startsWith("OK,CAPTURE,STREAM,STOP") } }
            runCatching { sendAndWait("VOFA,0", 500) { it.startsWith("OK,VOFA,") } }
            commandOk("BAUD,$target", "OK,BAUD")
            // Bluetooth (JDY-31) sits between the phone and the STM32 UART. Its
            // own UART baud is configured independently of the MCU via AT commands,
            // so a MCU-only switch leaves module<->MCU mismatched and the link dies
            // - that is exactly why baud "could not be adjusted" before.
            // Order / timing: the firmware applies the new MCU baud in a 3 s trial
            // and auto-rolls back unless HELLO is confirmed, so the module MUST be
            // retrained within that window and we must verify it actually switched
            // (otherwise the MCU rolls back and the link silently ends at the old
            // rate while we misreport success).
            if (transport == "BLUETOOTH") {
                sendJdy31BaudCommand(target)
                if (queryJdy31Baud() != target) {
                    // Module did not accept the AT switch (some JDY-31 firmware only
                    // parses AT while not in an active SPP session). The MCU trial
                    // will roll back to `previous` on its own; wait it out and
                    // re-handshake at the still-working rate instead of misreporting.
                    telemetryEnabled = false; captureEnabled = false; scopeAcquisition.stop()
                    preferences().edit().putInt("baud", previous).apply()
                    rememberedBluetoothBaud = previous
                    suppressAutoReconnect = true
                    Thread.sleep(3_300L)
                    handshakeAndInitialize("${btDevice?.name ?: btDevice?.address ?: "JDY-31"} SPP / 模块 UART 波特率需为 $previous")
                    if (awaitHello(15_000L)) {
                        suppressAutoReconnect = false
                        toast("JDY-31 未接受 AT 波特率切换，已保持 $previous baud。USB/CH340 直连可支持更高波特率；或在模块断电时以串口工具发送 AT+BAUD 配置 JDY-31。")
                        appendLog("JDY-31 未确认 AT+BAUD 切换，放弃切换到 $target，保持 $previous")
                        return@runIo
                    }
                    throw IOException("JDY-31 未接受波特率切换，且恢复握手失败")
                }
            }
            telemetryEnabled = false; captureEnabled = false; scopeAcquisition.stop()
            preferences().edit().putInt("baud", target).apply()
            rememberedBluetoothBaud = target
            suppressAutoReconnect = true
            closeTransportForBaudSwitch()
            Thread.sleep(180L)
            openTransportAt(transport, btDevice, usbDevice, target)
            if (awaitHello(15_000L)) {
                suppressAutoReconnect = false
                val note = if (transport == "BLUETOOTH") "；已同步 JDY-31 模块 UART 至 $target" else ""
                toast("串口已切换到 $target baud$note")
                appendLog("波特率切换成功：$previous -> $target$note")
                return@runIo
            }

            // HELLO at the new rate failed even though the module was verified.
            // Restore the module's UART baud to `previous` so the firmware's own
            // rollback (MCU trial) can re-handshake at the working rate.
            if (transport == "BLUETOOTH") runCatching { sendJdy31BaudCommand(previous) }
            closeTransportForBaudSwitch()
            Thread.sleep(3_300L)
            preferences().edit().putInt("baud", previous).apply()
            rememberedBluetoothBaud = previous
            openTransportAt(transport, btDevice, usbDevice, previous)
            val restored = awaitHello(15_000L)
            suppressAutoReconnect = false
            if (restored) {
                mainHandler.post { baudSpinner.setSelection(C8Protocol.BAUD_RATES.indexOf(previous).coerceAtLeast(0)) }
                throw IOException("目标波特率 $target 握手未确认，已回退到 $previous baud。如需更高波特率请用 USB/CH340 直连。")
            }
            throw IOException("切换到 $target 失败，且未能在 $previous 恢复连接。请检查 JDY-31 模块与 STM32 的 UART 波特率是否一致。")
        }
    }

    private fun closeTransportForBaudSwitch() {
        connected = false; readerRunning = false; helloReady = false
        statePollGeneration++; activeTransport = null
        runCatching { socket?.close() }; socket = null
        closeUsb()
        telemetryEnabled = false; captureEnabled = false; udpEnabled = false
        runCatching { udpSocket?.close() }; udpSocket = null
        scopeAcquisition.stop()
        responseLines.clear(); decoder.reset()
    }

    private fun openTransportAt(transport: String?, btDevice: BluetoothDevice?, usbDevice: UsbDevice?, baud: Int) {
        when (transport) {
            "BLUETOOTH" -> {
                val device = btDevice ?: throw IOException("缺少蓝牙设备引用")
                rememberedBluetoothDevice = device
                rememberedBluetoothBaud = baud
                connectBluetoothDevice(device, baud, automatic = false)
            }
            "USB" -> {
                val device = usbDevice ?: throw IOException("缺少 USB 设备引用")
                openUsbDevice(device, baud)
            }
            else -> throw IOException("未知串口传输类型：$transport")
        }
    }

    private fun awaitHello(timeoutMs: Long): Boolean {
        val deadline = SystemClock.elapsedRealtime() + timeoutMs
        while (SystemClock.elapsedRealtime() < deadline) {
            // Openers run on their own worker; allow them time to publish the transport
            // before treating a temporarily-null activeTransport as a failed attempt.
            if (helloReady && connected) return true
            Thread.sleep(50L)
        }
        return helloReady && connected
    }

    private fun handshakeAndInitialize(label: String) {
        try {
            var handshake = false
            var lastError: Exception? = null
            val retryCount = preferences().getInt("hello_retry_count", 12).coerceIn(1, 20)
            val retryIntervalMs = preferences().getInt("hello_retry_interval_ms", 180).coerceIn(50, 5000)
            for (attempt in 0 until retryCount) {
                try {
                    sendAndWait("HELLO", 900, ignoreUnknownCommand = true) { it == C8Protocol.HELLO }
                    handshake = true
                    break
                } catch (error: Exception) {
                    lastError = error
                    if (attempt < retryCount - 1) Thread.sleep(retryIntervalMs.toLong())
                }
            }
            if (!handshake) throw IOException("串口已打开但未完成 HELLO 握手；${lastError?.message ?: "无 READY 响应"}")
            mainHandler.post {
                statusText.text = "已连接：$label"
                connectButton.text = "断开连接"
                connectButton.isEnabled = true
            }
            appendLog("HELLO 握手成功；开始查询策略目录、频率、方向、GAIN、死区和遥测状态")
            val initQueries: List<Triple<String, Long, (String) -> Boolean>> = listOf(
                Triple("STRATEGY,CATALOG", 1000L, { s -> s.startsWith("STRATEGY,CATALOG,") }),
                Triple("BAUD,GET", 1200L, { s -> s.startsWith("BAUD,") }),
                Triple("FREQ,GET", 1500L, { s -> s.startsWith("FREQ,") }),
                Triple("DIR,GET", 1500L, { s -> s.startsWith("DIR,") }),
                Triple("RATIO,GET", 1500L, { s -> s.startsWith("RATIO,") }),
                Triple("GAIN,GET", 1500L, { s -> s.startsWith("GAIN,") }),
                Triple("STATE,GET", 1500L, { s -> s.startsWith("STATE,") }),
                Triple("DEADTIME,GET", 1500L, { s -> s.startsWith("DEADTIME,") }),
                Triple("VOFA,GET", 1500L, { s -> s.startsWith("VOFA,") })
            )
            initQueries.forEach { (cmd, timeout, matcher) -> runCatching { sendAndWait(cmd, timeout, matcher = matcher) } }
            // 每次连接都从固件读取调制策略；不再使用内置默认表或本地缓存。
            readStrategiesFromFirmware()
            startLiveStatePolling()
            // A dropped link clears captureEnabled while the user still expects a
            // live waveform. Re-arm the stream after the handshake so an automatic
            // reconnect cannot leave the scope frozen on the last captured screen.
            if (captureDesired && !captureEnabled) {
                val window = preferences().getInt("wave_window_ms", 100)
                mainHandler.postDelayed({ if (connected && captureDesired) startScope(window) }, 800L)
            }
        } catch (error: Exception) { onTransportLost(error) }
    }

    private fun startLiveStatePolling() {
        val generation = ++statePollGeneration
        thread(name = "C8T6-state-poll") {
            while (connected && generation == statePollGeneration) {
                if (!parameterIoActive) {
                    runCatching { sendAndWait("STATE,GET", 900) { it.startsWith("STATE,") } }
                }
                try { Thread.sleep(500L) } catch (_: InterruptedException) { break }
            }
        }
    }

    private fun handleProtocolLine(line: String) {
        val values = C8Protocol.telemetry(line)
        if (values != null) {
            val frequency = values[0].coerceAtLeast(0.0)
            val ratio = values[1]
            val mode = values[2].roundToInt()
            val waveform = values[3].roundToInt()
            val carrierParam = values[4]
            val carrier = when (mode) {
                1 -> frequency * carrierParam
                2 -> chmCarrier(frequency, carrierParam.roundToInt(), chmBanks)
                3 -> frequency
                5 -> 0.0
                else -> carrierParam
            }
            val temp = ntcTemperature(values[9])
            val sample = TelemetrySample(
                SystemClock.elapsedRealtime(), frequency, ratio, mode, waveform, carrier,
                values[5], values[6], values[7], values[8], temp
            )
            latestTelemetry = sample
            synchronized(telemetryLock) {
                telemetrySamples.addLast(sample)
                while (telemetrySamples.size > 12_000) telemetrySamples.removeFirst()
            }
            currentFrequencyHz = frequency; currentModeId = mode; currentWaveformId = waveform
            currentVoltage = C8Protocol.displayVoltageRatio(mode, ratio, waveform)
            currentSpeedKmh = runCatching { speedModel(frequency) }.getOrDefault(0.0)
            if (udpEnabled) forwardTelemetryUdp(sample)
            mainHandler.post { updateLiveLabels() }
            return
        }
        responseLines.offer(line)
        appendLog("RX  $line")
        when {
            line.startsWith("HELLO,C8T6_VVVF,READY") -> helloReady = true
            line.startsWith("BAUD,") -> line.split(',').getOrNull(1)?.toIntOrNull()?.takeIf { it in C8Protocol.BAUD_RATES }?.let { rate ->
                preferences().edit().putInt("baud", rate).apply()
                mainHandler.post { baudSpinner.setSelection(C8Protocol.BAUD_RATES.indexOf(rate).coerceAtLeast(0)) }
            }
            line.startsWith("STATE,") -> parseState(line)
            line.startsWith("FREQ,") -> line.split(',').getOrNull(1)?.toDoubleOrNull()?.let { currentFrequencyHz = it / 10.0 }
            line.startsWith("DIR,") -> line.split(',').getOrNull(1)?.toIntOrNull()?.let { currentDirection = it }
            line.startsWith("RATIO,") -> parseRatioState(line)
            line.startsWith("GAIN,") -> line.split(',').getOrNull(1)?.toIntOrNull()?.let {
                lastAppliedGainRaw = it
                currentGain = it / 100.0
            }
            line.startsWith("STRATEGY,CATALOG,") -> parseFirmwareCatalog(line)
            line.startsWith("VOFA,") -> {
                val fields = line.split(',')
                val enabled = fields.getOrNull(1)?.toIntOrNull()
                val interval = fields.getOrNull(2)?.toIntOrNull()
                if (enabled != null) telemetryEnabled = enabled != 0
                if (interval != null && interval in 1..1000) preferences().edit().putInt("telemetry_ms", interval).apply()
            }
            line.startsWith("FAULT,BKIN") -> mainHandler.post {
                statusText.text = "硬件保护：IPM BKIN 故障已锁存：$line"
                appendLog("硬件保护事件：$line（请检查母线与驱动，必要时发送 FAULT,CLEAR）")
            }
            line.startsWith("ERR,") -> mainHandler.post { statusText.text = "控制器错误：$line" }
        }
        mainHandler.post { updateLiveLabels() }
    }

    private fun parseState(line: String) {
        val f = line.split(',')
        if (f.size != 12) return
        currentFrequencyHz = (f[1].toDoubleOrNull() ?: 0.0) / 10.0
        currentDirection = f[2].toIntOrNull() ?: 0
        currentModeId = f[3].toIntOrNull() ?: 0
        currentWaveformId = f[4].toIntOrNull() ?: 0
        val ratio = (f[5].toDoubleOrNull() ?: 0.0) / C8Protocol.SCALE_RATIO
        currentVoltage = C8Protocol.displayVoltageRatio(currentModeId, ratio, currentWaveformId)
        currentSpeedKmh = runCatching { speedModel(currentFrequencyHz) }.getOrDefault(0.0)
        val carrierParam = (f[6].toDoubleOrNull() ?: 0.0) / C8Protocol.SCALE_FREQ
        val carrier = when (currentModeId) {
            1 -> currentFrequencyHz * carrierParam
            2 -> chmCarrier(currentFrequencyHz, carrierParam.roundToInt(), chmBanks)
            3 -> currentFrequencyHz
            5 -> 0.0              // DTC hysteresis: no carrier (matches telemetry decoding)
            else -> carrierParam
        }
        val sample = TelemetrySample(SystemClock.elapsedRealtime(), currentFrequencyHz, ratio, currentModeId,
            currentWaveformId, carrier, (f[7].toDoubleOrNull() ?: 0.0) / 1000.0,
            (f[8].toDoubleOrNull() ?: 0.0) / 1000.0, (f[9].toDoubleOrNull() ?: 0.0) / 1000.0,
            (f[10].toDoubleOrNull() ?: 0.0) / 1000.0, ntcTemperature(f[11].toDoubleOrNull() ?: Double.NaN))
        latestTelemetry = sample
        synchronized(telemetryLock) { telemetrySamples.addLast(sample); while (telemetrySamples.size > 12_000) telemetrySamples.removeFirst() }
    }


    private fun parseRatioState(line: String) {
        val f = line.split(',')
        if (f.size != 5) return
        val down = f[1].toIntOrNull() ?: return
        val up = f[2].toIntOrNull() ?: return
        val coast = f[3].toIntOrNull() ?: return
        if (down !in 1..5000 || up !in 1..5000) return
        if (coast != 0) currentNotch = 9 else if (currentNotch == 9) currentNotch = 10
        preferences().edit().putInt("notch", currentNotch)
            .putString("ratio_down", "%.3f".format(Locale.US, down / 1000.0))
            .putString("ratio_up", "%.3f".format(Locale.US, up / 1000.0)).apply()
        mainHandler.post {
            tractionLever?.selectedNotch = currentNotch
            updateLiveLabels()
        }
    }

    private fun parseFirmwareCatalog(line: String) {
        val f = line.split(',')
        if (f.size < 3) return
        val count = f[2].toIntOrNull() ?: return
        if (count <= 0) return
        val payload = f.drop(3)
        if (payload.size % count != 0) return
        val width = payload.size / count
        val catalog = (0 until count).mapNotNull { i ->
            val off = i * width
            val id = payload[off].toIntOrNull() ?: return@mapNotNull null
            val local = chmBanks.firstOrNull { it.id == id }
            if (width >= 4) {
                // 旧目录布局：id,name,a_num,seg_num
                val name = payload[off + 1]
                ChmBank(id, name, payload[off + 2].toIntOrNull() ?: local?.anglesPerQuadrant ?: 0,
                    payload[off + 3].toIntOrNull() ?: local?.segmentsPerHalf ?: 0,
                    local?.modulationMin ?: 0.0, local?.modulationMax ?: 1.0)
            } else {
                // 当前固件：id,a_num,seg_num（width=3）。CP/EP 计算型策略没有
                // 查表模型，名称必须从枚举解析，否则会显示成 "Bank 4"。
                val name = computedBankName(id) ?: local?.name ?: "Bank $id"
                ChmBank(id, name,
                    payload.getOrNull(off + 1)?.toIntOrNull() ?: local?.anglesPerQuadrant ?: 0,
                    payload.getOrNull(off + 2)?.toIntOrNull() ?: local?.segmentsPerHalf ?: 0,
                    local?.modulationMin ?: 0.0, local?.modulationMax ?: 1.0)
            }
        }
        if (catalog.isNotEmpty()) {
            // 旧固件只上报 4 个查表策略时，保留 CP/EP 选项。
            chmBanks = withComputedBanks(catalog.sortedBy { it.id })
            mainHandler.post { updateStrategyCurve(); appendLog("已从固件确认开关角目录：${chmBanks.joinToString { "${it.id}:${it.name}" }}") }
        }
    }

    private fun handleWavePacket(packet: C8Protocol.WavePacket) {
        if (!captureEnabled) return
        scopeAcquisition.process(packet)
        // Snapshots are coalesced by the fixed-rate UI loop (refreshCurrentChart).
        // Posting one per packet copies the full trace + flux deque on the main
        // looper for every frame, which starves redraws and freezes the picture.
    }

    private fun ntcTemperature(adc: Double): Double {
        val n = adc.roundToInt()
        if (n <= 0 || n >= 4095) return Double.NaN
        val ratio = (5000.0 * n) / (47000.0 * (4095.0 - n))
        val invK = (1.0 / 298.15) + (1.0 / 4130.0) * kotlin.math.ln(ratio)
        return if (invK <= 0.0) Double.NaN else 1.0 / invK - 273.15
    }

    private fun sendLine(command: String) {
        if (!connected) throw IOException("串口未连接")
        val bytes = (command + "\r\n").toByteArray(StandardCharsets.US_ASCII)
        synchronized(writeLock) {
            val out = bridgeOutput
            val bt = socket
            when {
                out != null -> { out.write(bytes); out.flush() }
                bt != null -> { bt.outputStream.write(bytes); bt.outputStream.flush() }
                else -> (usbPort ?: throw IOException("串口/桥接均未连接")).write(bytes, 1500)
            }
        }
        appendLog("TX  $command")
    }

    private fun sendAndWait(
        command: String,
        timeoutMs: Long = 2000,
        ignoreUnknownCommand: Boolean = false,
        matcher: (String) -> Boolean
    ): String = synchronized(requestLock) {
        sendLine(command)
        val token = command.substringBefore(',').trim().uppercase()
        val deadline = SystemClock.elapsedRealtime() + timeoutMs
        while (SystemClock.elapsedRealtime() < deadline) {
            val line = responseLines.poll(100, java.util.concurrent.TimeUnit.MILLISECONDS) ?: continue
            if (line == "ERR,UNKNOWN_COMMAND" && ignoreUnknownCommand) continue
            if (line.startsWith("ERR,")) {
                // 桥接模式下 PC 的查询也在同一条串口上：只把与本命令相关的
                // 错误当作自己的失败，其余错误留给日志，避免误判。
                val related = line == "ERR,UNKNOWN_COMMAND" || line.contains(token)
                if (related) throw IOException("$command：$line")
                continue
            }
            if (matcher(line)) return@synchronized line
        }
        throw IOException("等待应答超时：$command")
    }

    private fun commandOk(command: String, expected: String) {
        val reply = sendAndWait(command, 3000) { it == expected || it.startsWith(expected) }
        if (reply.startsWith("ERR,")) throw IOException(reply)
    }

    /** 连接类动作在 connected=false 时也必须能跑，不能走 runIo 的前置检查。 */
    private fun runConnect(block: () -> Unit) {
        thread(name = "C8T6-connect") {
            try { block() } catch (error: Exception) {
                appendLog("连接失败：${error.message ?: error.javaClass.simpleName}")
                mainHandler.post { toast("连接失败：${error.message}") }
            }
        }
    }

    private fun runIo(block: () -> Unit) {
        if (!connected) { toast("请先连接控制器"); return }
        thread(name = "C8T6-command") {
            try { block() } catch (error: Exception) {
                appendLog("ERROR ${error.message ?: error.javaClass.simpleName}")
                mainHandler.post { toast("操作失败：${error.message}") }
            }
        }
    }

    private fun onTransportLost(error: Exception) {
        if (!connected) return
        val lostTransport = activeTransport
        connected = false; readerRunning = false; captureEnabled = false; telemetryEnabled = false
        statePollGeneration++
        activeTransport = null
        stopReverseBridge()
        runCatching { socket?.close() }; socket = null
        runCatching { bridgeSocket?.close() }; bridgeSocket = null; bridgeOutput = null
        closeUsb()
        mainHandler.post {
            statusText.text = "通信中断：${error.message}"
            connectButton.text = "连接蓝牙"; connectButton.isEnabled = true
            toast("通信中断：${error.message}")
        }
        appendLog("通信中断：${error.message}")
        if (lostTransport == "BLUETOOTH") scheduleBluetoothReconnect(error.message ?: "蓝牙串口断开")
        else if (lostTransport == "BRIDGE") scheduleBridgeReconnect(error.message ?: "PC 桥接断开")
    }

    private fun disconnectTransport(reason: String) {
        suppressAutoReconnect = true
        reconnectTask?.let { mainHandler.removeCallbacks(it) }; reconnectTask = null
        connected = false; readerRunning = false; captureEnabled = false; telemetryEnabled = false
        statePollGeneration++
        activeTransport = null
        stopReverseBridge()
        runCatching { socket?.close() }; socket = null
        runCatching { bridgeSocket?.close() }; bridgeSocket = null; bridgeOutput = null
        closeUsb()
        runCatching { udpSocket?.close() }; udpSocket = null; udpEnabled = false
        mainHandler.post {
            statusText.text = "已断开：$reason"
            connectButton.text = "连接蓝牙"; connectButton.isEnabled = true
            scopeView?.snapshot = scopeAcquisition.snapshot()
        }
        appendLog("已断开：$reason")
    }

    private fun closeUsb() {
        runCatching { usbIoManager?.stop() }; usbIoManager = null
        runCatching { usbPort?.close() }; usbPort = null
        runCatching { usbConnection?.close() }; usbConnection = null
    }

    private fun connectionFailed(error: Exception) {
        statusText.text = "连接失败：${error.message}"
        connectButton.text = "连接蓝牙"; connectButton.isEnabled = true
        appendLog("连接失败：${error.message}")
    }

    private fun startTelemetry(intervalField: EditText, udpHost: String? = null, udpPort: Int = 1347) {
        val interval = intervalField.text.toString().toIntOrNull()?.coerceIn(1, 1000) ?: 10
        runIo {
            var reply = sendAndWait("VOFA,1,$interval", 2500) { it.startsWith("OK,VOFA,") || it.startsWith("ERR,VOFA") }
            if (reply.startsWith("ERR,VOFA")) reply = sendAndWait("VOFA,1", 2500) { it.startsWith("OK,VOFA,") }
            telemetryEnabled = true
            if (udpHost != null && udpHost.isNotBlank()) startUdpForwarding(udpHost, udpPort)
            preferences().edit().putInt("telemetry_ms", interval).apply()
            runOnUiThread { toast("实时遥测已启动（${interval} ms）") }
        }
    }

    private fun startTelemetry(interval: Int) {
        runIo {
            var reply = sendAndWait("VOFA,1,$interval", 2500) { it.startsWith("OK,VOFA,") || it.startsWith("ERR,VOFA") }
            if (reply.startsWith("ERR,VOFA")) reply = sendAndWait("VOFA,1", 2500) { it.startsWith("OK,VOFA,") }
            telemetryEnabled = true
        }
    }

    private fun stopTelemetry() {
        runIo {
            sendAndWait("VOFA,0", 2000) { it.startsWith("OK,VOFA,") }
            telemetryEnabled = false
            udpEnabled = false; runCatching { udpSocket?.close() }; udpSocket = null
            toast("实时遥测已停止")
        }
    }

    private fun startUdpForwarding(host: String, port: Int) {
        require(port in 1..65535)
        runCatching { udpSocket?.close() }
        udpSocket = DatagramSocket()
        udpEnabled = true
        appendLog("VOFA+ UDP 转发目标：$host:$port（FireWater）")
    }

    private fun forwardTelemetryUdp(sample: TelemetrySample) {
        try {
            val host = preferences().getString("udp_host", "") ?: return
            val port = preferences().getInt("udp_port", 1347)
            val line = listOf(sample.frequencyHz, sample.ratio, sample.modeId.toDouble(), sample.waveformId.toDouble(),
                sample.carrierHz, sample.iu, sample.iv, sample.iw, sample.busV, sample.temperatureC)
                .joinToString(",") { if (it.isFinite()) "%.6g".format(Locale.US, it) else "nan" } + "\n"
            val bytes = line.toByteArray(StandardCharsets.US_ASCII)
            udpSocket?.send(DatagramPacket(bytes, bytes.size, InetAddress.getByName(host), port))
        } catch (_: Exception) { }
    }

    /** Push the latest captured snapshot to every visible scope view. */
    private fun postScopeSnapshot() {
        val snap = scopeAcquisition.snapshot()
        scopeView?.snapshot = snap
        driveScopeView?.snapshot = snap
        fluxTrajectoryView?.fluxSamples = snap.fluxTrajectory
        scopeStatusText?.text = "流：${snap.modeName} ｜ 丢帧 ${snap.droppedFrames} ｜ 断口 ${snap.gapCount} ｜ CRC 错 ${decoder.crcFailures} ｜ 轨迹 ${snap.fluxTrajectory.size} 点"
    }

    private fun startScope(window: Int) {
        if (window !in 0..100) { toast("窗口范围为 0～100 ms"); return }
        runIo {
            runCatching { sendAndWait("CAPTURE,STREAM,STOP", 1000) { it.startsWith("OK,CAPTURE,STREAM,STOP") } }
            val reply = sendAndWait("CAPTURE,STREAM,START,$window", 3000) { it.startsWith("OK,CAPTURE,STREAM,START,") }
            val f = reply.split(',')
            require(f.size == 8) { "波形采集启动应答字段错误：$reply" }
            val mode = f[4].uppercase(Locale.US)
            require(mode in setOf("NONE", "EVENT", "PWM", "DTC")) { "未知波形数据模式：$mode" }
            val coreHz = f[5].toDoubleOrNull() ?: 72_000_000.0
            val tickCycles = f[6].toIntOrNull() ?: 1
            val capturedFrequency = (f[7].toDoubleOrNull() ?: (currentFrequencyHz * C8Protocol.SCALE_FREQ)) /
                C8Protocol.SCALE_FREQ
            currentFrequencyHz = capturedFrequency.coerceAtLeast(0.0)
            scopeAcquisition.expectedFundamentalHz = capturedFrequency
            scopeAcquisition.begin(window, coreHz, tickCycles)
            captureEnabled = true
            captureDesired = true
            preferences().edit().putInt("wave_window_ms", window).apply()
            mainHandler.post {
                scopeView?.expectedFundamentalHz = capturedFrequency
                driveScopeView?.expectedFundamentalHz = capturedFrequency
                postScopeSnapshot()
                frequencyValueEdit?.let { frequencyUpdate(it, capturedFrequency) }
                updateLiveLabels()
                toast("U-V 波形流已启动：$mode，${window} ms 窗口；与三相电流遥测可并行")
            }
        }
    }

    private fun stopScopeInternal() {
        runCatching { sendAndWait("CAPTURE,STREAM,STOP", 1500) { it.startsWith("OK,CAPTURE,STREAM,STOP") } }
        captureEnabled = false; scopeAcquisition.stop()
    }

    private fun stopScope() {
        captureDesired = false
        runIo { stopScopeInternal(); mainHandler.post { postScopeSnapshot(); toast("U-V 波形采集已停止") } }
    }

    // One fixed-rate UI loop drives every live view. It is restarted in onResume
    // so a background/foreground cycle or an Activity recreation can never leave
    // the waveform frozen with no refresh scheduled. 50 ms keeps the sweep smooth
    // while making exactly one snapshot copy per frame instead of one per packet.
    private var chartLoopRunning = false
    private val chartRefreshTask = object : Runnable {
        override fun run() {
            if (!chartLoopRunning || isFinishing) return
            currentView?.let { view ->
                val copy = synchronized(telemetryLock) { telemetrySamples.toList() }
                view.setSamples(copy)
            }
            postScopeSnapshot()
            speedometerView?.speedKmh = currentSpeedKmh
            mainHandler.postDelayed(this, 50L)
        }
    }
    private fun refreshCurrentChart() {
        if (chartLoopRunning) return
        chartLoopRunning = true
        mainHandler.postDelayed(chartRefreshTask, 50L)
    }

    // ---------------------------------------------------------------------
    // Form utilities, persistence, CSV export and lifecycle
    // ---------------------------------------------------------------------
    /** Single source of truth for the nine waveform IDs used by the firmware. */
    private fun waveformLabels() = listOf(
        "SPWM 正弦", "DPWM0", "DPWM1", "DPWM2", "DPWM_MIN", "DPWM_MAX",
        "THI_SINE", "THI_TRIANGLE", "DPWM3"
    )
    /** 保证 CP/EP 计算型策略始终在目录里（它们没有本地 poly_model 查表模型）。 */
    private fun withComputedBanks(loaded: List<ChmBank>): List<ChmBank> {
        val knownIds = loaded.map { it.id }.toHashSet()
        val extras = COMPUTED_BANK_NAMES.mapIndexedNotNull { index, name ->
            val id = COMPUTED_BANK_BASE + index
            if (id in knownIds) null else ChmBank(id, name, 0, 0, 0.0, 1.0)
        }
        return (loaded + extras).sortedBy { it.id }
    }
    private fun bankLabelsForFamily(family: String): List<String> =
        chmBanks.filter { bankFamilyOf(it.id) == family }.map { "${it.id}  ${it.name}" }
    private fun bankLabels() = chmBanks.map { "${it.id}  ${it.name}" }
    private fun bankLabel(id: Int): String {
        val bank = chmBanks.firstOrNull { it.id == id } ?: chmBanks.firstOrNull()
        return bank?.let { "${it.id}  ${it.name}" } ?: "$id  (固件目录未提供)"
    }
    private fun selectedBankId(spinner: Spinner): Int {
        val label = spinner.selectedItem?.toString() ?: return 65535
        return Regex("^(-?\\d+)").find(label)?.groupValues?.get(1)?.toIntOrNull() ?: 65535
    }

    private fun addInputRow(parent: LinearLayout, field: EditText) {
        (field.parent as? ViewGroup)?.removeView(field)
        val row = hrow()
        row.addView(label(field.hint?.toString() ?: "参数", 12f), LinearLayout.LayoutParams(0, dp(46), 1f))
        row.addView(field, LinearLayout.LayoutParams(0, dp(46), 1.15f))
        parent.addView(row, matchWrap())
    }

    private fun addSpinnerRow(parent: LinearLayout, caption: String, field: Spinner, selected: String) {
        // Detach first so a rebuild (which calls removeAllViews on the container)
        // cannot leave a dangling parent reference that throws on re-add.
        (field.parent as? ViewGroup)?.removeView(field)
        val row = hrow()
        row.addView(label(caption, 12f), LinearLayout.LayoutParams(0, dp(46), 1f))
        row.addView(field, LinearLayout.LayoutParams(0, dp(46), 1.15f))
        parent.addView(row, matchWrap())
        val items = (0 until field.count).map { field.getItemAtPosition(it).toString() }
        val pos = items.indexOf(selected)
        if (pos >= 0) field.setSelection(pos)
    }

    /**
     * Dynamic form rows are rebuilt on every spinner change. Their fields are
     * long-lived members of the form, so they must be detached from the previous
     * row container first; re-adding an attached view throws
     * "The specified child already has a parent" and kills the activity.
     */
    private fun detachViews(vararg views: View) {
        views.forEach { view ->
            (view.parent as? ViewGroup)?.removeView(view)
        }
    }

    private fun Spinner.selectValue(value: String?) {
        if (value == null) return
        val items = (0 until count).map { getItemAtPosition(it).toString() }
        val pos = items.indexOf(value)
        if (pos >= 0) setSelection(pos)
    }

    private fun spinner(items: List<String>) = Spinner(this).apply { adapter = adapterFor(items) }
    private fun adapterFor(items: List<String>) = ArrayAdapter(this, android.R.layout.simple_spinner_item, items).apply {
        setDropDownViewResource(android.R.layout.simple_spinner_dropdown_item)
    }
    private fun edit(hintText: String, value: String, inputType: Int) = EditText(this).apply {
        hint = hintText; setSingleLine(true); this.inputType = inputType; setText(value)
        textSize = 14f; setTextColor(Palette.body); setHintTextColor(0xFF8794A5.toInt())
        setPadding(dp(8), 0, dp(8), 0)
    }
    private fun EditText.number(name: String): Double {
        val value = text.toString().trim().toDoubleOrNull() ?: throw IllegalArgumentException("$name 必须是数字")
        require(value.isFinite()) { "$name 必须是有限数值" }
        return value
    }
    private fun numericInput() = InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED
    private fun section(title: String) = TextView(this).apply {
        text = title; textSize = 16f; typeface = Typeface.DEFAULT_BOLD
        setTextColor(Palette.heading)
        setPadding(0, dp(1), 0, dp(5))
        tag = SECTION_TAG
    }
    private fun label(text: String, size: Float = 13f, bold: Boolean = false) = TextView(this).apply {
        this.text = text; textSize = size
        setTextColor(Palette.body)
        if (bold) typeface = Typeface.DEFAULT_BOLD
        setPadding(dp(1), dp(2), dp(1), dp(2))
    }
    private fun card() = LinearLayout(this).apply {
        orientation = LinearLayout.VERTICAL
        setBackgroundColor(Palette.card)
        setPadding(dp(10), dp(8), dp(10), dp(10))
    }

    /**
     * Page container that turns the established `page.addView(section("..."))`
     * plus `page.addView(child)` sequence into white cards on the light page
     * background: each section heading opens a new card and every following
     * child is appended to it until the next heading arrives. The page building
     * code stays as it is, yet the result carries the same card structure as the
     * desktop-derived layout.
     */
    private inner class CardPageLayout(context: Context) : LinearLayout(context) {
        private var activeCard: LinearLayout? = null

        init {
            orientation = VERTICAL
            setPadding(0, 0, 0, dp(6))
        }

        override fun addView(child: View?, index: Int, params: ViewGroup.LayoutParams?) {
            if (child == null) {
                super.addView(child, index, params)
                return
            }
            if (child.tag == SECTION_TAG) {
                val box = card()
                child.setPadding(0, 0, 0, dp(5))
                box.addView(child, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT))
                // Always go through the three-argument super call: the two-argument
                // ViewGroup overloads delegate back into this override.
                super.addView(box, -1, LinearLayout.LayoutParams(
                    LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT
                ).apply { topMargin = dp(8) })
                activeCard = box
                return
            }
            val target = activeCard
            if (target == null) {
                super.addView(child, index, params)
            } else {
                target.addView(child, linearParams(params))
            }
        }

        private fun linearParams(params: ViewGroup.LayoutParams?): LinearLayout.LayoutParams = when {
            params is LinearLayout.LayoutParams -> params
            params != null -> LinearLayout.LayoutParams(params.width, params.height)
            else -> LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT)
        }
    }

    private fun sectionPage() = CardPageLayout(this)
    private fun vbox() = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(dp(3), dp(3), dp(3), dp(3)) }
    private fun hrow() = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL }
    private fun button(title: String, action: () -> Unit) = Button(this).apply {
        text = title; isAllCaps = false; textSize = 13f; setOnClickListener { action() }
    }
    private fun dp(value: Int) = (value * resources.displayMetrics.density).roundToInt()
    private fun matchWrap() = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT).apply {
        setMargins(0, dp(2), 0, dp(2))
    }
    private fun weighted() = LinearLayout.LayoutParams(0, dp(46), 1f).apply { setMargins(dp(2), dp(2), dp(2), dp(2)) }

    private fun updateLiveLabels() {
        val mode = when (currentModeId) {
            0 -> "异步"; 1 -> "同步"; 2 -> "开关角"; 3 -> "方波"
            255 -> "级联"; 5 -> "DTC（${dtcFluxTypeLabel(accelSegments.firstOrNull { it.mode == "DTC" })}）"
            else -> "模式 $currentModeId"
        }
        val direction = if (currentDirection == 0) "前进 U-V-W" else "反转 U-W-V"
        val t = latestTelemetry

        driveFrequencyText?.text = "%.2f Hz".format(Locale.US, currentFrequencyHz)
        driveStrategyText?.text = "调制策略 · $mode"
        driveVoltageText?.text = "电压 %.1f ％ ｜ GAIN %.2f".format(Locale.US, currentVoltage * 100.0, currentGain)
        driveElectricalText?.text = if (t == null) "Iu/Iv/Iw · 母线 · 温度：等待遥测" else
            "Iu %.2f · Iv %.2f · Iw %.2f A\n母线 %.1f V ｜ IPM %s%s".format(
                Locale.US, t.iu, t.iv, t.iw, t.busV,
                if (t.temperatureC.isFinite()) "%.1f ℃".format(Locale.US, t.temperatureC) else "-- ℃",
                liveCarrierText(t))
        driveNotchText?.text = "$currentNotch ${notchLabels[currentNotch]}"
        driveNotchZoneText?.text = notchZoneText(currentNotch)

        scopeFrequencyText?.text = "%.2f Hz".format(Locale.US, currentFrequencyHz)
        scopeStrategyText?.text = mode
        scopeVoltageText?.text = "%.1f %%".format(Locale.US, currentVoltage * 100.0)

        tractionLever?.selectedNotch = currentNotch
        directionLever?.direction = currentDirection
        gainValueText?.text = "%.2f".format(Locale.US, currentGain)
        gainLever?.let { lever -> if (!lever.isDragging) lever.gain = currentGain }
        frequencyValueEdit?.let { frequencyUpdate(it, currentFrequencyHz) }
        // Programmatic echoes must not re-trigger the real-time GAIN watchers.
        updatingGainUi = true
        gainValueEdit?.let { field -> if (!field.hasFocus()) field.setText("%.2f".format(Locale.US, currentGain)) }
        gainSeekBar?.progress = (currentGain * 100.0).roundToInt().coerceIn(0, 200)
        updatingGainUi = false
        scopeView?.expectedFundamentalHz = currentFrequencyHz
        driveScopeView?.expectedFundamentalHz = currentFrequencyHz
        speedometerView?.speedKmh = currentSpeedKmh
        connectionDot?.setTextColor(if (connected) 0xFF16A34A.toInt() else 0xFF9AA5B1.toInt())
    }

    private fun appendLog(message: String) {
        synchronized(logLines) {
            logLines.addLast("[${System.currentTimeMillis()}] $message")
            while (logLines.size > 800) logLines.removeFirst()
        }
        mainHandler.post { refreshLogText() }
    }

    private fun refreshLogText() {
        val view = logText ?: return
        val copy = synchronized(logLines) { logLines.toList() }
        view.text = copy.joinToString("\n")
    }

    private fun exportCurrentCsv() {
        val samples = synchronized(telemetryLock) { telemetrySamples.toList() }
        val csv = buildString {
            append("elapsed_ms,frequency_hz,modulation_ratio,mode_id,waveform_id,carrier_hz,Iu_A,Iv_A,Iw_A,Vdc_V,temperature_C\n")
            samples.forEach { s ->
                append(listOf(s.timeMs, s.frequencyHz, s.ratio, s.modeId, s.waveformId, s.carrierHz, s.iu, s.iv, s.iw, s.busV, s.temperatureC).joinToString(",") { it.toString() })
                append('\n')
            }
        }
        exportDocument("c8t6_current_voltage.csv", csv, "text/csv")
    }

    /** Export the reconstructed normalized flux locus (PC-compatible CSV format). */
    private fun exportFluxCsv() {
        val csv = scopeAcquisition.exportFluxCsv()
        if (csv.lines().size <= 1) { toast("尚无磁链轨迹数据可导出"); return }
        exportDocument("c8t6_flux_locus.csv", csv, "text/csv")
    }

    private fun exportDocument(filename: String, content: String, mime: String) {
        pendingDocument = filename to content
        val intent = Intent(Intent.ACTION_CREATE_DOCUMENT).apply {
            addCategory(Intent.CATEGORY_OPENABLE); type = mime
            putExtra(Intent.EXTRA_TITLE, filename)
        }
        @Suppress("DEPRECATION")
        startActivityForResult(intent, createFileRequest)
    }

    private fun toast(message: String) = mainHandler.post { Toast.makeText(this, message, Toast.LENGTH_SHORT).show() }

    @Deprecated("Legacy callback for Android 6–13 file picker and Bluetooth enable flow")
    override fun onActivityResult(requestCode: Int, resultCode: Int, data: Intent?) {
        super.onActivityResult(requestCode, resultCode, data)
        if (requestCode == bluetoothEnableRequest && resultCode == RESULT_OK) refreshPairedDevicesWithPermission()
        if (requestCode == createFileRequest && resultCode == RESULT_OK) {
            val uri: Uri? = data?.data
            val payload = pendingDocument
            pendingDocument = null
            if (uri != null && payload != null) {
                thread(name = "C8T6-CSV-export") {
                    try {
                        contentResolver.openOutputStream(uri)?.use { it.write(payload.second.toByteArray(StandardCharsets.UTF_8)) }
                        toast("已导出 ${payload.first}")
                    } catch (error: Exception) { toast("导出失败：${error.message}") }
                }
            }
        }
    }

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, grantResults: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (requestCode == permissionRequest) {
            if (grantResults.firstOrNull() == PackageManager.PERMISSION_GRANTED) refreshPairedDevices()
            else toast("需要蓝牙连接权限才能使用 JDY-31 / HC-05")
        }
    }

    @Deprecated("Deprecated platform callback; kept for compatibility")
    override fun onActivityReenter(resultCode: Int, data: Intent?) { super.onActivityReenter(resultCode, data) }

    override fun onResume() {
        super.onResume()
        refreshCurrentChart()
    }

    override fun onPause() {
        if (strategyFormsA.isNotEmpty() || strategyFormsD.isNotEmpty()) {
            runCatching { captureVisibleStrategyForms(); persistLocalStrategyProfile() }
        }
        chartLoopRunning = false
        mainHandler.removeCallbacks(chartRefreshTask)
        super.onPause()
    }

    override fun onDestroy() {
        activityClosing = true
        chartLoopRunning = false
        mainHandler.removeCallbacks(chartRefreshTask)
        reconnectTask?.let { mainHandler.removeCallbacks(it) }; reconnectTask = null
        disconnectTransport("应用退出")
        if (usbReceiverRegistered) runCatching { unregisterReceiver(usbPermissionReceiver) }
        mainHandler.removeCallbacksAndMessages(null)
        super.onDestroy()
    }
}

private fun StrategySegment.deepCopy(): StrategySegment = copy(
    cascadeTiers = cascadeTiers.map { it.copy() }.toMutableList()
)

/** Marks a TextView produced by [MainActivity.section] as a card heading. */
private const val SECTION_TAG = "c8t6.sectionHeading"

/**
 * Shared palette: light page background, white cards, deep-blue headings and
 * muted body text, matching the desktop-derived layout the phone build follows.
 */
private object Palette {
    val page = 0xFFF5F7FA.toInt()
    val card = 0xFFFFFFFF.toInt()
    val heading = 0xFF1C3557.toInt()
    val body = 0xFF35445B.toInt()
    val title = 0xFF152238.toInt()
    val subtitle = 0xFF536273.toInt()
    val navActive = 0xFFD9E8F8.toInt()
    val navIdle = 0xFFE8EDF3.toInt()
}
