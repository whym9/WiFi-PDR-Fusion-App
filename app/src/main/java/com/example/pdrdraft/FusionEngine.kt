package com.example.pdrdraft

import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

private const val MAP_W = 50.0
private const val MAP_H = 104.0

private const val WIFI_MIN_CONF = 0.2
private const val WIFI_MIN_OVERLAP = 10
private const val WIFI_MAX_JUMP = 40.0
class FusionEngine {

    data class WifiFix(
        val wallTimeMs: Long,
        val sensorTsNs: Long?,
        val x: Double?,
        val y: Double?,
        val accepted: Boolean,
        val confidence: Double,
        val overlapBest: Int,
        val reason: String
    )

    data class Anchor(
        val pdrX: Double,
        val pdrY: Double,
        val wifiX: Double,
        val wifiY: Double
    )

    data class FusedPose(
        val wallTimeMs: Long,
        val x: Double,
        val y: Double,
        val rawYaw: Double,
        val yawOffset: Double,
        val fusedYaw: Double,
        val stepScale: Double,
        val initializedByWifi: Boolean,
        val wifiAcceptedCount: Int,
        val wifiRejectedCount: Int,
        val trajectory: List<Pair<Float, Float>>
    )

    data class FusionEvent(
        val type: String,
        val wallTimeMs: Long,
        val x: Double,
        val y: Double,
        val rawYaw: Double,
        val yawOffset: Double,
        val fusedYaw: Double,
        val stepScale: Double,
        val confidence: Double?,
        val overlapBest: Int?,
        val reason: String?
    )

    companion object {
        private const val WIFI_MIN_CONF = 0.60
        private const val WIFI_MIN_OVERLAP = 30

        private const val YAW_LR = 0.20
        private const val SCALE_LR = 0.15
        private const val MIN_ANCHOR_MOVE = 2.0
        private const val MIN_SCALE_RATIO = 0.67
        private const val MAX_SCALE_RATIO = 1.50
        private const val MAP_W = 50.0
        private const val MAP_H = 104.0

        private const val WIFI_MAX_JUMP = 8.0

        // keep disabled for now because noisy WiFi teaches wrong yaw/scale
        private const val ENABLE_WIFI_LEARNING = false
    }

    private var fusedX = 0.0
    private var fusedY = 0.0

    private var rawYaw = 0.0
    private var yawOffset = 0.0
    private var stepScale = 1.0

    private var initialized = false
    private var prevAnchor: Anchor? = null

    private var wifiAccepted = 0
    private var wifiRejected = 0

    private val fusedTrajectory = mutableListOf(0f to 0f)

    fun reset() {
        fusedX = 0.0
        fusedY = 0.0
        rawYaw = 0.0
        yawOffset = 0.0
        stepScale = 1.0
        initialized = false
        prevAnchor = null
        wifiAccepted = 0
        wifiRejected = 0
        fusedTrajectory.clear()
        fusedTrajectory.add(0f to 0f)
    }

    fun onPdrStep(step: PdrEngine.StepEvent): Pair<FusedPose, FusionEvent> {
        rawYaw = step.rawYaw

        if (!initialized) {
            // before first WiFi anchor: do not move visual/fused position
            rawYaw = step.rawYaw

            val pose = currentPose(step.wallTimeMs)
            val event = FusionEvent(
                type = "PDR_STEP_RAW",
                wallTimeMs = step.wallTimeMs,
                x = fusedX,
                y = fusedY,
                rawYaw = rawYaw,
                yawOffset = yawOffset,
                fusedYaw = fusedYaw(),
                stepScale = stepScale,
                confidence = null,
                overlapBest = null,
                reason = null
            )
            return pose to event
        }

        val yawTotal = wrapPi(step.rawYaw + yawOffset)
        val scaledL = step.stepLengthMeters * stepScale

        val nx = fusedX + scaledL * cos(yawTotal)
        val ny = fusedY + scaledL * sin(yawTotal)

        if (nx in 0.0..MAP_W && ny in 0.0..MAP_H) {
            fusedX = nx
            fusedY = ny
        } else {

        }

        rawYaw = step.rawYaw
        fusedTrajectory.add(fusedX.toFloat() to fusedY.toFloat())

        val pose = currentPose(step.wallTimeMs)
        val event = FusionEvent(
            type = "PDR_STEP_FUSED",
            wallTimeMs = step.wallTimeMs,
            x = fusedX,
            y = fusedY,
            rawYaw = rawYaw,
            yawOffset = yawOffset,
            fusedYaw = fusedYaw(),
            stepScale = stepScale,
            confidence = null,
            overlapBest = null,
            reason = null
        )
        return pose to event
    }

    private fun rejectWifi(fix: WifiFix, type: String, reason: String): Pair<FusedPose, FusionEvent> {
        wifiRejected += 1
        val pose = currentPose(fix.wallTimeMs)

        val event = FusionEvent(
            type = type,
            wallTimeMs = fix.wallTimeMs,
            x = fusedX,
            y = fusedY,
            rawYaw = rawYaw,
            yawOffset = yawOffset,
            fusedYaw = fusedYaw(),
            stepScale = stepScale,
            confidence = fix.confidence,
            overlapBest = fix.overlapBest,
            reason = reason
        )

        return pose to event
    }

    fun applyWifiFix(fix: WifiFix): Pair<FusedPose, FusionEvent> {
        rawYaw = rawYaw // keep last raw yaw

        if (!fix.accepted || fix.x == null || fix.y == null) {
            wifiRejected += 1
            val pose = currentPose(fix.wallTimeMs)
            val event = FusionEvent(
                type = "WIFI_REJECT",
                wallTimeMs = fix.wallTimeMs,
                x = fusedX,
                y = fusedY,
                rawYaw = rawYaw,
                yawOffset = yawOffset,
                fusedYaw = fusedYaw(),
                stepScale = stepScale,
                confidence = fix.confidence,
                overlapBest = fix.overlapBest,
                reason = fix.reason
            )
            return pose to event
        }

//        if (fix.confidence < WIFI_MIN_CONF || fix.overlapBest < WIFI_MIN_OVERLAP) {
//            wifiRejected += 1
//            val pose = currentPose(fix.wallTimeMs)
//            val event = FusionEvent(
//                type = "WIFI_REJECT_THRESHOLD",
//                wallTimeMs = fix.wallTimeMs,
//                x = fusedX,
//                y = fusedY,
//                rawYaw = rawYaw,
//                yawOffset = yawOffset,
//                fusedYaw = fusedYaw(),
//                stepScale = stepScale,
//                confidence = fix.confidence,
//                overlapBest = fix.overlapBest,
//                reason = fix.reason
//            )
//            return pose to event
//        }

        val xw = fix.x
        val yw = fix.y

        if (xw !in 0.0..MAP_W || yw !in 0.0..MAP_H) {
            return rejectWifi(
                fix,
                "WIFI_REJECT_BOUNDS",
                "WiFi outside map: x=$xw y=$yw"
            )
        }

        if (initialized) {
            val jump = hypot(xw - fusedX, yw - fusedY)
//            if (jump > WIFI_MAX_JUMP) {
//                return rejectWifi(
//                    fix,
//                    "WIFI_REJECT_JUMP",
//                    "jump=$jump from fused=($fusedX,$fusedY) to wifi=($xw,$yw)"
//                )
//            }
        }
        if (!initialized) {
            initialized = true
            fusedX = xw
            fusedY = yw

            fusedTrajectory.clear()
            fusedTrajectory.add(fusedX.toFloat() to fusedY.toFloat())

            wifiAccepted += 1

            prevAnchor = Anchor(
                pdrX = fusedX,
                pdrY = fusedY,
                wifiX = xw,
                wifiY = yw
            )

            val pose = currentPose(fix.wallTimeMs)
            val event = FusionEvent(
                type = "WIFI_INIT",
                wallTimeMs = fix.wallTimeMs,
                x = fusedX,
                y = fusedY,
                rawYaw = rawYaw,
                yawOffset = yawOffset,
                fusedYaw = fusedYaw(),
                stepScale = stepScale,
                confidence = fix.confidence,
                overlapBest = fix.overlapBest,
                reason = fix.reason
            )
            return pose to event
        }

        val xp = fusedX
        val yp = fusedY

        val anchor = prevAnchor
        if (anchor != null) {
            val dpX = xp - anchor.pdrX
            val dpY = yp - anchor.pdrY
            val dwX = xw - anchor.wifiX
            val dwY = yw - anchor.wifiY

            val dpNorm = hypot(dpX, dpY)
            val dwNorm = hypot(dwX, dwY)

            if (dpNorm >= MIN_ANCHOR_MOVE && dwNorm >= MIN_ANCHOR_MOVE) {
                val angPdr = atan2(dpY, dpX)
                val angWifi = atan2(dwY, dwX)

                val deltaYaw = wrapPi(angWifi - angPdr)
                yawOffset = wrapPi(yawOffset + YAW_LR * deltaYaw)

                var scaleRatio = dwNorm / max(dpNorm, 1e-6)
                scaleRatio = scaleRatio.coerceIn(MIN_SCALE_RATIO, MAX_SCALE_RATIO)

                stepScale *= ((1.0 - SCALE_LR) + SCALE_LR * scaleRatio)
                stepScale = stepScale.coerceIn(0.5, 2.0)
            }
        }

        fusedX = xw
        fusedY = yw
        fusedTrajectory.add(fusedX.toFloat() to fusedY.toFloat())
        wifiAccepted += 1

        prevAnchor = Anchor(
            pdrX = fusedX,
            pdrY = fusedY,
            wifiX = xw,
            wifiY = yw
        )

        val pose = currentPose(fix.wallTimeMs)
        val event = FusionEvent(
            type = "WIFI_SNAP",
            wallTimeMs = fix.wallTimeMs,
            x = fusedX,
            y = fusedY,
            rawYaw = rawYaw,
            yawOffset = yawOffset,
            fusedYaw = fusedYaw(),
            stepScale = stepScale,
            confidence = fix.confidence,
            overlapBest = fix.overlapBest,
            reason = fix.reason
        )
        return pose to event
    }

    fun currentPose(wallTimeMs: Long): FusedPose {
        return FusedPose(
            wallTimeMs = wallTimeMs,
            x = fusedX,
            y = fusedY,
            rawYaw = rawYaw,
            yawOffset = yawOffset,
            fusedYaw = fusedYaw(),
            stepScale = stepScale,
            initializedByWifi = initialized,
            wifiAcceptedCount = wifiAccepted,
            wifiRejectedCount = wifiRejected,
            trajectory = fusedTrajectory.toList()
        )
    }

    private fun fusedYaw(): Double = wrapPi(rawYaw + yawOffset)

    private fun wrapPi(a: Double): Double {
        var x = a
        while (x > Math.PI) x -= 2.0 * Math.PI
        while (x < -Math.PI) x += 2.0 * Math.PI
        return x
    }
}