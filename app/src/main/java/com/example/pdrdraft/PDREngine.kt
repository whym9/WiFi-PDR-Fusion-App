package com.example.pdrdraft

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow
import kotlin.math.sin
import kotlin.math.sqrt

class PdrEngine {

    data class StepEvent(
        val wallTimeMs: Long,
        val sensorTsNs: Long,
        val rawYaw: Double,
        val stepLengthMeters: Double,
        val pdrX: Double,
        val pdrY: Double,
        val totalDistanceMeters: Double,
        val stepCount: Int,
        val beta: Double
    )

    data class State(
        val wallTimeMs: Long,
        val sensorTsNs: Long,
        val x: Double,
        val y: Double,
        val yaw: Double,
        val steps: Int,
        val totalDistance: Double,
        val beta: Double,
        val trajectory: List<Pair<Float, Float>>,
        val lastStepDetected: Boolean,
        val lastStepLength: Double,
        val isStationary: Boolean
    )

    companion object {
        // close to python defaults
        private const val DEFAULT_FS = 125.0
        private const val LP_ALPHA = 0.20
        private const val HP_ALPHA = 0.92

        private const val STEP_HEIGHT = 0.30
        private const val STEP_DIST_S = 1.50

        private const val STATIC_WIN_S = 0.50
        private const val STATIC_ACC_MEAN_TOL = 0.30
        private const val STATIC_ACC_STD_TOL = 0.15

        private const val PRIOR_STEP_LEN = 0.78

        private const val Q_YAW = 1e-4
        private const val Q_BIAS = 1e-6

        private const val MIN_STEP_LEN = 0.30
        private const val MAX_STEP_LEN = 1.50

        private const val DEFAULT_BETA = 0.65
    }

    private var gravityX = 0.0
    private var gravityY = 0.0
    private var gravityZ = 0.0

    private var lpAccMag = 0.0
    private var hpAccMag = 0.0
    private var prevLpAccMag = 0.0

    private var lastGyroSensorTsNs = 0L
    private var yaw = 0.0
    private var gyroBiasZ = 0.0

    private var pYaw = 0.1
    private var pBias = 0.01

    private var x = 0.0
    private var y = 0.0
    private var steps = 0
    private var totalDistance = 0.0
    private var beta = DEFAULT_BETA

    private var lastStepSensorTsNs = 0L
    private var lastStateWallMs = 0L
    private var lastStateSensorNs = 0L

    private val trajectory = mutableListOf(0f to 0f)

    // rolling windows
    private data class AccSample(
        val wallMs: Long,
        val sensorNs: Long,
        val accMagRaw: Double,
        val accMagDyn: Double,
        val accMagStepSignal: Double
    )

    private val accSamples = ArrayDeque<AccSample>()
    private val staticSegmentSamples = ArrayDeque<Double>()
    private val currentMovingStepRawFactors = mutableListOf<Double>()

    private var currentlyStationary = false
    private var hadStationaryBeforeMoving = false

    fun reset() {
        gravityX = 0.0
        gravityY = 0.0
        gravityZ = 0.0

        lpAccMag = 0.0
        hpAccMag = 0.0
        prevLpAccMag = 0.0

        lastGyroSensorTsNs = 0L
        yaw = 0.0
        gyroBiasZ = 0.0

        pYaw = 0.1
        pBias = 0.01

        x = 0.0
        y = 0.0
        steps = 0
        totalDistance = 0.0
        beta = DEFAULT_BETA

        lastStepSensorTsNs = 0L
        lastStateWallMs = 0L
        lastStateSensorNs = 0L

        accSamples.clear()
        staticSegmentSamples.clear()
        currentMovingStepRawFactors.clear()

        currentlyStationary = false
        hadStationaryBeforeMoving = false

        trajectory.clear()
        trajectory.add(0f to 0f)
    }

    fun onGyroscope(
        wallTimeMs: Long,
        sensorTsNs: Long,
        gx: Float,
        gy: Float,
        gz: Float
    ): State {
        val gzD = gz.toDouble()
        val dt = if (lastGyroSensorTsNs != 0L) {
            ((sensorTsNs - lastGyroSensorTsNs).toDouble() / 1e9).coerceIn(1e-4, 0.1)
        } else {
            1.0 / DEFAULT_FS
        }

        // lightweight version of python yaw+bias integration
        val f01 = -dt
        pYaw = pYaw + 2.0 * f01 * 0.0 + Q_YAW * dt
        pBias = pBias + Q_BIAS * dt

        yaw = wrapPi(yaw + (gzD - gyroBiasZ) * dt)

        // very small bias adaptation when near-stationary
        if (currentlyStationary) {
            gyroBiasZ = 0.995 * gyroBiasZ + 0.005 * gzD
        }

        lastGyroSensorTsNs = sensorTsNs
        lastStateWallMs = wallTimeMs
        lastStateSensorNs = sensorTsNs

        return buildState(
            lastStepDetected = false,
            lastStepLength = 0.0
        )
    }

    fun onAccelerometer(
        wallTimeMs: Long,
        sensorTsNs: Long,
        ax: Float,
        ay: Float,
        az: Float
    ): Pair<State, StepEvent?> {
        val axD = ax.toDouble()
        val ayD = ay.toDouble()
        val azD = az.toDouble()

        // low-pass gravity estimate
        gravityX = (1.0 - LP_ALPHA) * gravityX + LP_ALPHA * axD
        gravityY = (1.0 - LP_ALPHA) * gravityY + LP_ALPHA * ayD
        gravityZ = (1.0 - LP_ALPHA) * gravityZ + LP_ALPHA * azD

        val rawMag = sqrt(axD * axD + ayD * ayD + azD * azD)

        val dynX = axD - gravityX
        val dynY = ayD - gravityY
        val dynZ = azD - gravityZ
        val dynMag = sqrt(dynX * dynX + dynY * dynY + dynZ * dynZ)

        // step signal: simple low-pass then high-pass style
        prevLpAccMag = lpAccMag
        lpAccMag = 0.85 * lpAccMag + 0.15 * rawMag
        hpAccMag = HP_ALPHA * (hpAccMag + lpAccMag - prevLpAccMag)

        val s = AccSample(
            wallMs = wallTimeMs,
            sensorNs = sensorTsNs,
            accMagRaw = rawMag,
            accMagDyn = dynMag,
            accMagStepSignal = hpAccMag
        )
        accSamples.addLast(s)

        trimOldSamples(sensorTsNs)
        updateStationaryState()

        lastStateWallMs = wallTimeMs
        lastStateSensorNs = sensorTsNs

        val detected = detectStep()
        if (detected == null) {
            return buildState(
                lastStepDetected = false,
                lastStepLength = 0.0
            ) to null
        }

        val rawFactor = computeRawWeinbergFactorAround(detected.sensorNs)
        currentMovingStepRawFactors.add(rawFactor)

        val stepLen = (beta * rawFactor)
            .coerceIn(MIN_STEP_LEN, MAX_STEP_LEN)

        x += stepLen * cos(yaw)
        y += stepLen * sin(yaw)
        steps += 1
        totalDistance += stepLen
        trajectory.add(x.toFloat() to y.toFloat())
        lastStepSensorTsNs = detected.sensorNs

        val ev = StepEvent(
            wallTimeMs = wallTimeMs,
            sensorTsNs = sensorTsNs,
            rawYaw = yaw,
            stepLengthMeters = stepLen,
            pdrX = x,
            pdrY = y,
            totalDistanceMeters = totalDistance,
            stepCount = steps,
            beta = beta
        )

        return buildState(
            lastStepDetected = true,
            lastStepLength = stepLen
        ) to ev
    }

    fun currentState(): State {
        return buildState(false, 0.0)
    }

    private fun buildState(
        lastStepDetected: Boolean,
        lastStepLength: Double
    ): State {
        return State(
            wallTimeMs = lastStateWallMs,
            sensorTsNs = lastStateSensorNs,
            x = x,
            y = y,
            yaw = yaw,
            steps = steps,
            totalDistance = totalDistance,
            beta = beta,
            trajectory = trajectory.toList(),
            lastStepDetected = lastStepDetected,
            lastStepLength = lastStepLength,
            isStationary = currentlyStationary
        )
    }

    private fun trimOldSamples(currentSensorNs: Long) {
        val keepNs = 4_000_000_000L // 4 sec
        while (accSamples.isNotEmpty() && currentSensorNs - accSamples.first().sensorNs > keepNs) {
            accSamples.removeFirst()
        }

        val staticKeepNs = 600_000_000L
        while (staticSegmentSamples.size > estimateWindowSamples(DEFAULT_FS, STATIC_WIN_S) * 2) {
            staticSegmentSamples.removeFirst()
        }
    }

    private fun detectStep(): AccSample? {
        if (accSamples.size < 7) return null

        val list = accSamples.toList()
        val midIdx = list.size - 4
        if (midIdx < 1 || midIdx + 1 >= list.size) return null

        val prev = list[midIdx - 1]
        val mid = list[midIdx]
        val next = list[midIdx + 1]

        val enoughTime = if (lastStepSensorTsNs == 0L) {
            true
        } else {
            ((mid.sensorNs - lastStepSensorTsNs).toDouble() / 1e9) >= STEP_DIST_S
        }

        if (!enoughTime) return null
        if (mid.accMagStepSignal <= STEP_HEIGHT) return null
        if (!(mid.accMagStepSignal > prev.accMagStepSignal && mid.accMagStepSignal > next.accMagStepSignal)) {
            return null
        }

        return mid
    }

    private fun updateStationaryState() {
        val need = estimateWindowSamples(DEFAULT_FS, STATIC_WIN_S)
        if (accSamples.size < need) return

        val recent = accSamples.takeLast(need)
        val mags = recent.map { it.accMagRaw }

        val mean = mags.average()
        val std = stddev(mags)

        val isStaticNow =
            abs(mean - 9.81) < STATIC_ACC_MEAN_TOL &&
                    std < STATIC_ACC_STD_TOL

        if (isStaticNow) {
            for (v in mags) {
                staticSegmentSamples.addLast(v)
            }
        }

        // moving -> stationary: close segment, update beta
        if (!currentlyStationary && isStaticNow) {
            if (hadStationaryBeforeMoving && currentMovingStepRawFactors.size >= 2) {
                val rawSum = currentMovingStepRawFactors.sum()
                if (rawSum > 1e-9) {
                    val candidate = currentMovingStepRawFactors.size * PRIOR_STEP_LEN / rawSum
                    beta = (0.8 * beta + 0.2 * candidate)
                        .coerceIn(0.35, 1.20)
                }
            }
            currentMovingStepRawFactors.clear()
        }

        // stationary -> moving
        if (currentlyStationary && !isStaticNow) {
            hadStationaryBeforeMoving = true
        }

        currentlyStationary = isStaticNow
    }

    private fun computeRawWeinbergFactorAround(centerSensorNs: Long): Double {
        val halfWindowNs = 400_000_000L // 0.4 s each side ~ 0.8 total, like python
        val vals = accSamples
            .filter { abs(it.sensorNs - centerSensorNs) <= halfWindowNs }
            .map { it.accMagRaw }

        if (vals.size < 3) return 1.0
        val diff = (vals.maxOrNull() ?: 0.0) - (vals.minOrNull() ?: 0.0)
        return max(0.01, diff).pow(0.25)
    }

    private fun estimateWindowSamples(fs: Double, seconds: Double): Int {
        return max(3, (fs * seconds).toInt())
    }

    private fun stddev(values: List<Double>): Double {
        if (values.isEmpty()) return 0.0
        val mean = values.average()
        var s = 0.0
        for (v in values) {
            val d = v - mean
            s += d * d
        }
        return sqrt(s / values.size)
    }

    private fun wrapPi(a: Double): Double {
        var x = a
        while (x > Math.PI) x -= 2.0 * Math.PI
        while (x < -Math.PI) x += 2.0 * Math.PI
        return x
    }
}