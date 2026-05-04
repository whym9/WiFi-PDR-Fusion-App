package com.example.pdrdraft

import android.Manifest
import android.content.pm.PackageManager
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.net.wifi.ScanResult
import android.net.wifi.WifiManager
import android.os.Build
import android.os.Bundle
import android.os.Environment
import android.os.Handler
import android.os.Looper
import android.util.Log
import android.widget.Button
import android.widget.TextView
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.io.FileWriter
import java.io.IOException
import java.net.HttpURLConnection
import java.net.SocketTimeoutException
import java.net.URL
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.Executors
import kotlin.concurrent.thread

class MainActivity : AppCompatActivity(), SensorEventListener {

    private lateinit var sensorManager: SensorManager
    private var accel: Sensor? = null
    private var gyro: Sensor? = null

    private lateinit var wifiManager: WifiManager

    private lateinit var tvStatus: TextView
    private lateinit var trajectoryView: TrajectoryView
    private lateinit var btnStart: Button
    private lateinit var btnStop: Button
    private lateinit var btnReset: Button

    private val pdrEngine = PdrEngine()
    private val fusionEngine = FusionEngine()

    private lateinit var imuLogger: CsvLogger
    private lateinit var wifiLogger: CsvLogger
    private lateinit var fusionLogger: CsvLogger

    private val mainHandler = Handler(Looper.getMainLooper())
    private val networkExecutor = Executors.newSingleThreadExecutor()

    private var isRunning = false
    private var currentRunId: String = ""
    private var lastKnownSensorTsNs: Long = 0L
    private var lastWifiRequestWallMs: Long = 0L
    private var wifiLoopThread: Thread? = null
    private lateinit var debugLogger: CsvLogger

    companion object {
        private const val REQ_CODE_PERMS = 1001

        // Поставь свой URL
        private const val LOCALIZER_URL = "http://10.101.9.214:8080/localize"
        // Для реального телефона нужен IP твоего ноутбука/сервера в одной сети, не 10.0.2.2

        private const val WIFI_REQUEST_INTERVAL_MS = 8_000L
        private const val HTTP_CONNECT_TIMEOUT_MS = 10000
        private const val HTTP_READ_TIMEOUT_MS = 30000
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)

        tvStatus = findViewById(R.id.tvStatus)
        trajectoryView = findViewById(R.id.trajectoryView)
        btnStart = findViewById(R.id.btnStart)
        btnStop = findViewById(R.id.btnStop)
        btnReset = findViewById(R.id.btnReset)

        sensorManager = getSystemService(SENSOR_SERVICE) as SensorManager
        accel = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
        gyro = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)

        wifiManager = applicationContext.getSystemService(WIFI_SERVICE) as WifiManager

        btnStart.setOnClickListener { startRun() }
        btnStop.setOnClickListener { stopRun() }
        btnReset.setOnClickListener { resetStateOnly() }

        requestNeededPermissions()

        trajectoryView.updateTrajectory(listOf(0f to 0f), 0f)
        tvStatus.text = "Ready"
    }

    override fun onDestroy() {
        super.onDestroy()
        stopRun()
        networkExecutor.shutdownNow()
    }

    private fun requestNeededPermissions() {
        val perms = mutableListOf<String>()

        if (ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_FINE_LOCATION)
            != PackageManager.PERMISSION_GRANTED
        ) {
            perms.add(Manifest.permission.ACCESS_FINE_LOCATION)
        }

        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            if (ContextCompat.checkSelfPermission(this, Manifest.permission.NEARBY_WIFI_DEVICES)
                != PackageManager.PERMISSION_GRANTED
            ) {
                perms.add(Manifest.permission.NEARBY_WIFI_DEVICES)
            }
        }

        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) {
            if (ContextCompat.checkSelfPermission(this, Manifest.permission.WRITE_EXTERNAL_STORAGE)
                != PackageManager.PERMISSION_GRANTED
            ) {
                perms.add(Manifest.permission.WRITE_EXTERNAL_STORAGE)
            }
        }

        if (perms.isNotEmpty()) {
            ActivityCompat.requestPermissions(this, perms.toTypedArray(), REQ_CODE_PERMS)
        }
    }

    private fun startRun() {
        if (isRunning) return
        debugLogger = CsvLogger(makeDownloadsFile("debug_run_$currentRunId"))
        debugLogger.start("ts,message")
        debugLog("RUN_START")
        debugLog("LOCALIZER_URL=$LOCALIZER_URL")
        currentRunId = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
        resetEngines()
        try {
            imuLogger = CsvLogger(makeDownloadsFile("imu_run_$currentRunId.csv"))
            wifiLogger = CsvLogger(makeDownloadsFile("wifi_run_$currentRunId.csv"))
            fusionLogger = CsvLogger(makeDownloadsFile("fusion_run_$currentRunId.csv"))
        } catch (e: Exception) {
            debugLog("Logger start failed: ${e.message}")
            e.printStackTrace()
            return
        }

        imuLogger.start("wall_time_ms,sensor_ts_ns,type,x,y,z,accuracy")
        wifiLogger.start("wall_time_ms,sensor_ts_ns,scan_id,bssid,ssid,rssi,freq_mhz")
        fusionLogger.start("wall_time_ms,event_type,x,y,raw_yaw,yaw_offset,fused_yaw,step_scale,confidence,overlap_best,wifi_x,wifi_y,reason")

        accel?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME)
        }
        gyro?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME)
        }

        isRunning = true
        lastWifiRequestWallMs = 0L

        startWifiLoop()
        updateUi()

        appendFusionEventLine(
            wallTimeMs = System.currentTimeMillis(),
            eventType = "RUN_START",
            x = 0.0,
            y = 0.0,
            rawYaw = 0.0,
            yawOffset = 0.0,
            fusedYaw = 0.0,
            stepScale = 1.0,
            confidence = null,
            overlapBest = null,
            reason = currentRunId
        )
    }
    private fun debugLog(msg: String) {
        if (::debugLogger.isInitialized) {
            val ts = System.currentTimeMillis()
            debugLogger.append("$ts,${csvSafe(msg)}")
        }
    }
    private fun stopRun() {
        if (::debugLogger.isInitialized) debugLogger.stop()
        if (!isRunning) {
            closeLoggersIfOpen()
            return
        }

        isRunning = false
        sensorManager.unregisterListener(this)

        wifiLoopThread?.interrupt()
        wifiLoopThread = null

        appendFusionEventLine(
            wallTimeMs = System.currentTimeMillis(),
            eventType = "RUN_STOP",
            x = fusionEngine.currentPose(System.currentTimeMillis()).x,
            y = fusionEngine.currentPose(System.currentTimeMillis()).y,
            rawYaw = fusionEngine.currentPose(System.currentTimeMillis()).rawYaw,
            yawOffset = fusionEngine.currentPose(System.currentTimeMillis()).yawOffset,
            fusedYaw = fusionEngine.currentPose(System.currentTimeMillis()).fusedYaw,
            stepScale = fusionEngine.currentPose(System.currentTimeMillis()).stepScale,
            confidence = null,
            overlapBest = null,
            reason = currentRunId
        )

        closeLoggersIfOpen()
        updateUi()
    }

    private fun resetStateOnly() {
        resetEngines()
        trajectoryView.updateTrajectory(listOf(0f to 0f), 0f)
        updateUi()
    }

    private fun resetEngines() {
        pdrEngine.reset()
        fusionEngine.reset()
        lastKnownSensorTsNs = 0L
    }

    override fun onSensorChanged(event: SensorEvent) {
        if (!isRunning) return

        val wallMs = System.currentTimeMillis()
        val sensorNs = event.timestamp
        lastKnownSensorTsNs = sensorNs

        when (event.sensor.type) {
            Sensor.TYPE_ACCELEROMETER -> {
                val ax = event.values[0]
                val ay = event.values[1]
                val az = event.values[2]
                val accuracy = event.accuracy

                imuLogger.append("$wallMs,$sensorNs,ACCEL,$ax,$ay,$az,$accuracy")

                val (state, stepEvent) = pdrEngine.onAccelerometer(
                    wallTimeMs = wallMs,
                    sensorTsNs = sensorNs,
                    ax = ax,
                    ay = ay,
                    az = az
                )

                if (stepEvent != null) {
                    val (pose, fusionEvent) = fusionEngine.onPdrStep(stepEvent)

                    appendFusionEventLine(
                        wallTimeMs = fusionEvent.wallTimeMs,
                        eventType = fusionEvent.type,
                        x = fusionEvent.x,
                        y = fusionEvent.y,
                        rawYaw = fusionEvent.rawYaw,
                        yawOffset = fusionEvent.yawOffset,
                        fusedYaw = fusionEvent.fusedYaw,
                        stepScale = fusionEvent.stepScale,
                        confidence = fusionEvent.confidence,
                        overlapBest = fusionEvent.overlapBest,
                        reason = fusionEvent.reason
                    )

                    renderPose(pose)
                } else {
//                    val pose = fusionEngine.currentPose(wallMs)
//                    renderPose(pose)
                }
            }

            Sensor.TYPE_GYROSCOPE -> {
                val gx = event.values[0]
                val gy = event.values[1]
                val gz = event.values[2]
                val accuracy = event.accuracy

                imuLogger.append("$wallMs,$sensorNs,GYRO,$gx,$gy,$gz,$accuracy")

                pdrEngine.onGyroscope(
                    wallTimeMs = wallMs,
                    sensorTsNs = sensorNs,
                    gx = gx,
                    gy = gy,
                    gz = gz
                )

                val pose = fusionEngine.currentPose(wallMs)
                renderPose(pose)
            }
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit

    private fun renderPose(pose: FusionEngine.FusedPose) {
        runOnUiThread {
            trajectoryView.updateTrajectory(
                pose.trajectory,
                pose.fusedYaw.toFloat()
            )
            updateUi()
        }
    }

    private fun updateUi() {
        val pdrState = pdrEngine.currentState()
        val pose = fusionEngine.currentPose(System.currentTimeMillis())

        val imuPath = if (::imuLogger.isInitialized) imuLogger.file.absolutePath else "-"
        val wifiPath = if (::wifiLogger.isInitialized) wifiLogger.file.absolutePath else "-"
        val fusionPath = if (::fusionLogger.isInitialized) fusionLogger.file.absolutePath else "-"

        tvStatus.text = buildString {
            append(if (isRunning) "Running\n" else "Stopped\n")
            append("Run: $currentRunId\n")
            append("PDR steps: ${pdrState.steps}\n")
            append("PDR beta: %.3f\n".format(Locale.US, pdrState.beta))
            append("PDR stationary: ${pdrState.isStationary}\n")
            append("Fused X: %.2f  Y: %.2f\n".format(Locale.US, pose.x, pose.y))
            append("Raw yaw: %.2f\n".format(Locale.US, pose.rawYaw))
            append("Yaw offset: %.2f\n".format(Locale.US, pose.yawOffset))
            append("Fused yaw: %.2f\n".format(Locale.US, pose.fusedYaw))
            append("Step scale: %.3f\n".format(Locale.US, pose.stepScale))
            append("WiFi accepted: ${pose.wifiAcceptedCount}, rejected: ${pose.wifiRejectedCount}\n")
            append("IMU log: $imuPath\n")
            append("WiFi log: $wifiPath\n")
            append("Fusion log: $fusionPath")
        }
    }

    private fun startWifiLoop() {
        Log.d("WIFI", "Loop started")
        wifiLoopThread?.interrupt()

        wifiLoopThread = thread(start = true, name = "wifi-loop") {
            while (!Thread.currentThread().isInterrupted) {
                try {
                    if (!isRunning) break

                    val now = System.currentTimeMillis()
                    if (now - lastWifiRequestWallMs >= WIFI_REQUEST_INTERVAL_MS) {
                        lastWifiRequestWallMs = now
                        handleWifiCycle()
                    }

                    Thread.sleep(500)
                } catch (_: InterruptedException) {
                    break
                } catch (e: Exception) {
                    appendFusionEventLine(
                        wallTimeMs = System.currentTimeMillis(),
                        eventType = "WIFI_LOOP_ERROR",
                        x = fusionEngine.currentPose(System.currentTimeMillis()).x,
                        y = fusionEngine.currentPose(System.currentTimeMillis()).y,
                        rawYaw = fusionEngine.currentPose(System.currentTimeMillis()).rawYaw,
                        yawOffset = fusionEngine.currentPose(System.currentTimeMillis()).yawOffset,
                        fusedYaw = fusionEngine.currentPose(System.currentTimeMillis()).fusedYaw,
                        stepScale = fusionEngine.currentPose(System.currentTimeMillis()).stepScale,
                        confidence = null,
                        overlapBest = null,
                        reason = e.message ?: "wifi loop error"
                    )
                }
            }
        }
    }

    private fun handleWifiCycle() {
        debugLog("handleWifiCycle enter")
        val wallMs = System.currentTimeMillis()
        val sensorNs = lastKnownSensorTsNs

        val scanResults = safeGetWifiScanResults()
        debugLog("WIFI_scan size: ${scanResults.size}")
        if (scanResults.isEmpty()) {
            appendFusionEventLine(
                wallTimeMs = wallMs,
                eventType = "WIFI_SCAN_EMPTY",
                x = fusionEngine.currentPose(wallMs).x,
                y = fusionEngine.currentPose(wallMs).y,
                rawYaw = fusionEngine.currentPose(wallMs).rawYaw,
                yawOffset = fusionEngine.currentPose(wallMs).yawOffset,
                fusedYaw = fusionEngine.currentPose(wallMs).fusedYaw,
                stepScale = fusionEngine.currentPose(wallMs).stepScale,
                confidence = null,
                overlapBest = null,
                reason = "No scan results"
            )
            return
        }

        val scanId = "scan_$wallMs"

        for (r in scanResults) {
            val bssid = csvSafe(r.BSSID)
            val ssid = csvSafe(r.SSID)
            wifiLogger.append("$wallMs,$sensorNs,$scanId,$bssid,$ssid,${r.level},${r.frequency}")
        }

        debugLog("WIFI_Sending request")
        networkExecutor.execute {
            val response = safePostWifiScan(
                url = LOCALIZER_URL,
                runId = currentRunId,
                wallTimeMs = wallMs,
                sensorTsNs = sensorNs,
                scanResults = scanResults
            )
            debugLog("posting to $LOCALIZER_URL with aps=${scanResults.size}")
            if (!isRunning) return@execute

            if (response == null) {
                debugLog("returned null")
                val pose = fusionEngine.currentPose(wallMs)

                appendFusionEventLine(
                    wallTimeMs = wallMs,
                    eventType = "WIFI_SERVER_ERROR",
                    x = pose.x,
                    y = pose.y,
                    rawYaw = pose.rawYaw,
                    yawOffset = pose.yawOffset,
                    fusedYaw = pose.fusedYaw,
                    stepScale = pose.stepScale,
                    confidence = null,
                    overlapBest = null,
                    reason = "Server unavailable / timeout"
                )

                renderPose(pose)
                return@execute
            }

            debugLog("response accepted=${response.accepted} x=${response.x} y=${response.y}")
            val beforePose = fusionEngine.currentPose(wallMs)

            appendFusionEventLine(
                wallTimeMs = wallMs,
                eventType = "WIFI_RAW",
                x = beforePose.x,
                y = beforePose.y,
                rawYaw = beforePose.rawYaw,
                yawOffset = beforePose.yawOffset,
                fusedYaw = beforePose.fusedYaw,
                stepScale = beforePose.stepScale,
                confidence = response.confidence,
                overlapBest = response.overlapBest,
                reason = "server accepted=${response.accepted}; ${response.reason}",
                wifiX = response.x,
                wifiY = response.y
            )
            val fix = FusionEngine.WifiFix(
                wallTimeMs = wallMs,
                sensorTsNs = sensorNs,
                x = response.x,
                y = response.y,
                accepted = response.accepted,
                confidence = response.confidence,
                overlapBest = response.overlapBest,
                reason = response.reason
            )

            val (pose, event) = fusionEngine.applyWifiFix(fix)

            appendFusionEventLine(
                wallTimeMs = event.wallTimeMs,
                eventType = event.type,
                x = event.x,
                y = event.y,
                rawYaw = event.rawYaw,
                yawOffset = event.yawOffset,
                fusedYaw = event.fusedYaw,
                stepScale = event.stepScale,
                confidence = event.confidence,
                overlapBest = event.overlapBest,
                reason = event.reason,
                wifiX = response.x,
                wifiY = response.y
            )

            renderPose(pose)
        }
    }

    private fun safeGetWifiScanResults(): List<ScanResult> {
        return try {
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                if (ContextCompat.checkSelfPermission(this, Manifest.permission.NEARBY_WIFI_DEVICES)
                    != PackageManager.PERMISSION_GRANTED
                ) {
                    return emptyList()
                }
            }

            if (ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_FINE_LOCATION)
                != PackageManager.PERMISSION_GRANTED
            ) {
                return emptyList()
            }

            try {
                wifiManager.startScan()
            } catch (_: Exception) {
            }

            wifiManager.scanResults ?: emptyList()
        } catch (_: Exception) {
            emptyList()
        }
    }

    private fun safePostWifiScan(
        url: String,
        runId: String,
        wallTimeMs: Long,
        sensorTsNs: Long,
        scanResults: List<ScanResult>
    ): LocalizeResponse? {
        var conn: HttpURLConnection? = null
        return try {
            val payload = JSONObject().apply {
                put("run_id", runId)
                put("scan_wall_time_ms", wallTimeMs)
                put("scan_sensor_time_ns", sensorTsNs)

                val aps = JSONArray()
                for (r in scanResults) {
                    val ap = JSONObject()
                    ap.put("bssid", r.BSSID ?: "")
                    ap.put("ssid", r.SSID ?: "")
                    ap.put("rssi", r.level)
                    ap.put("freq_mhz", r.frequency)
                    aps.put(ap)
                }
                put("aps", aps)
            }

            debugLog("opening connection")
            conn = (URL(url).openConnection() as HttpURLConnection).apply {
                requestMethod = "POST"
                connectTimeout = HTTP_CONNECT_TIMEOUT_MS
                readTimeout = HTTP_READ_TIMEOUT_MS
                doOutput = true
                setRequestProperty("Content-Type", "application/json")
            }

            conn.outputStream.use { os ->
                os.write(payload.toString().toByteArray(Charsets.UTF_8))
                os.flush()
            }

            val code = conn.responseCode
            if (code !in 200..299) {
                println("HTTP code = $code")
                return null
            }

            val body = conn.inputStream.bufferedReader().use { it.readText() }
            parseLocalizeResponse(body)
        } catch (e: SocketTimeoutException) {
            debugLog("SocketTimeOutException: ${e.message}")
            null
        } catch (e: IOException) {
            debugLog("IOException: ${e.javaClass.simpleName} ${e.message}")
            null
        } catch (e: Exception) {
            debugLog("Exception: ${e.javaClass.simpleName} ${e.message}")
            null
        } finally {
            conn?.disconnect()
        }
    }

    private fun parseLocalizeResponse(body: String): LocalizeResponse? {
        return try {
            val obj = JSONObject(body)

            LocalizeResponse(
                accepted = obj.optBoolean("accepted", false),
                x = if (obj.has("x") && !obj.isNull("x")) obj.optDouble("x") else null,
                y = if (obj.has("y") && !obj.isNull("y")) obj.optDouble("y") else null,
                confidence = obj.optDouble("confidence", 0.0),
                overlapBest = obj.optInt("overlap_best", 0),
                reason = obj.optString("reason", "ok")
            )
        } catch (_: Exception) {
            null
        }
    }

    private fun appendFusionEventLine(
        wallTimeMs: Long,
        eventType: String,
        x: Double,
        y: Double,
        rawYaw: Double,
        yawOffset: Double,
        fusedYaw: Double,
        stepScale: Double,
        confidence: Double?,
        overlapBest: Int?,
        reason: String?,
        wifiX: Double? = null,
        wifiY: Double? = null
    ) {
        if (!::fusionLogger.isInitialized) return

        val confStr = confidence?.toString() ?: ""
        val overlapStr = overlapBest?.toString() ?: ""
        val reasonStr = csvSafe(reason ?: "")

        val wifiXStr = wifiX?.toString() ?: ""
        val wifiYStr = wifiY?.toString() ?: ""

        fusionLogger.append(
            "$wallTimeMs,$eventType,$x,$y,$rawYaw,$yawOffset,$fusedYaw,$stepScale,$confStr,$overlapStr,$wifiXStr,$wifiYStr,$reasonStr"
        )
    }

    private fun closeLoggersIfOpen() {
        if (::imuLogger.isInitialized) imuLogger.stop()
        if (::wifiLogger.isInitialized) wifiLogger.stop()
        if (::fusionLogger.isInitialized) fusionLogger.stop()
    }

    private fun makeDownloadsFile(name: String): File {
        val dir = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
            Environment.getExternalStoragePublicDirectory(Environment.DIRECTORY_DOWNLOADS) ?: filesDir
        } else {
            Environment.getExternalStoragePublicDirectory(Environment.DIRECTORY_DOWNLOADS)
        }

        if (!dir.exists()) dir.mkdirs()
        return File(dir, name)
    }

    private fun csvSafe(s: String): String {
        return "\"" + s.replace("\"", "\"\"") + "\""
    }

    data class LocalizeResponse(
        val accepted: Boolean,
        val x: Double?,
        val y: Double?,
        val confidence: Double,
        val overlapBest: Int,
        val reason: String
    )

    class CsvLogger(val file: File) {
        private var writer: FileWriter? = null

        fun start(header: String) {
            stop()
            writer = FileWriter(file, false)
            writer?.append(header)
            writer?.append('\n')
            writer?.flush()
        }

        @Synchronized
        fun append(line: String) {
            try {
                writer?.append(line)
                writer?.append('\n')
                writer?.flush()
            } catch (_: Exception) {
            }
        }

        fun stop() {
            try {
                writer?.flush()
                writer?.close()
            } catch (_: Exception) {
            } finally {
                writer = null
            }
        }
    }
}