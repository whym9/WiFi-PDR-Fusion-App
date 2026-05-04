package com.example.pdrdraft

import android.content.Context
import android.graphics.*
import android.util.AttributeSet
import android.view.View
import kotlin.math.*

class TrajectoryView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    private val mapW = 50f
    private val mapH = 104f

    // For testing: zoomed visible window around current point
    private val viewportW = 50f
    private val viewportH = 104f

    private val pad = 16f

    private var points: List<Pair<Float, Float>> = emptyList()
    private var headingRad: Float = 0f

    private val gridPaint = Paint().apply {
        color = Color.LTGRAY
        strokeWidth = 1f
    }

    private val borderPaint = Paint().apply {
        color = Color.DKGRAY
        strokeWidth = 3f
        style = Paint.Style.STROKE
    }

    private val pathPaint = Paint().apply {
        color = Color.BLUE
        strokeWidth = 5f
        isAntiAlias = true
    }

    private val currentPaint = Paint().apply {
        color = Color.RED
        style = Paint.Style.FILL
        isAntiAlias = true
    }

    private val startPaint = Paint().apply {
        color = Color.GREEN
        style = Paint.Style.FILL
        isAntiAlias = true
    }

    private val textPaint = Paint().apply {
        color = Color.BLACK
        textSize = 28f
        isAntiAlias = true
    }

    private val headingPaint = Paint().apply {
        color = Color.MAGENTA
        strokeWidth = 5f
        isAntiAlias = true
    }

    fun updateTrajectory(newPoints: List<Pair<Float, Float>>, heading: Float) {
        points = newPoints
        headingRad = heading
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)

        if (points.isEmpty()) {
            drawEmptyMap(canvas)
            return
        }

        val current = points.last()

// 🔁 swap here too
        val cx = current.second
        val cy = current.first

        val left = (cx - viewportW / 2f).coerceIn(0f, mapW - viewportW)
        val bottom = (cy - viewportH / 2f).coerceIn(0f, mapH - viewportH)

        drawGrid(canvas, left, bottom)

        for (i in 1 until points.size) {
            val p1 = mapToScreen(points[i - 1], left, bottom)
            val p2 = mapToScreen(points[i], left, bottom)
            canvas.drawLine(p1.first, p1.second, p2.first, p2.second, pathPaint)
        }

        val start = mapToScreen(points.first(), left, bottom)
        canvas.drawCircle(start.first, start.second, 10f, startPaint)

        val cur = mapToScreen(current, left, bottom)
        canvas.drawCircle(cur.first, cur.second, 13f, currentPaint)

        val arrowLen = 45f
        val hx = cur.first + arrowLen * cos(headingRad)
        val hy = cur.second - arrowLen * sin(headingRad)
        canvas.drawLine(cur.first, cur.second, hx, hy, headingPaint)

        canvas.drawText(
            "View: x=${left.toInt()}..${(left + viewportW).toInt()}, y=${bottom.toInt()}..${(bottom + viewportH).toInt()}",
            pad,
            32f,
            textPaint
        )
    }

    private fun mapToScreen(
        p: Pair<Float, Float>,
        left: Float,
        bottom: Float
    ): Pair<Float, Float> {

        val scale = min(
            (width - 2f * pad) / viewportW,
            (height - 2f * pad) / viewportH
        )

        // 🔁 SWAP AXES HERE
        val px = p.second   // was x → now horizontal
        val py = p.first    // was y → now vertical

        val sx = pad + (px - left) * scale
        val sy = height - pad - (py - bottom) * scale

        return sx to sy
    }

    private fun drawGrid(canvas: Canvas, left: Float, bottom: Float) {
        val scale = min(
            (width - 2f * pad) / viewportW,
            (height - 2f * pad) / viewportH
        )

        val right = left + viewportW
        val top = bottom + viewportH

        val rectLeft = pad
        val rectTop = height - pad - viewportH * scale
        val rectRight = pad + viewportW * scale
        val rectBottom = height - pad

        canvas.drawRect(rectLeft, rectTop, rectRight, rectBottom, borderPaint)

        var x = floor(left / 5f) * 5f
        while (x <= right) {
            val sx = pad + (x - left) * scale
            canvas.drawLine(sx, rectTop, sx, rectBottom, gridPaint)
            x += 5f
        }

        var y = floor(bottom / 5f) * 5f
        while (y <= top) {
            val sy = height - pad - (y - bottom) * scale
            canvas.drawLine(rectLeft, sy, rectRight, sy, gridPaint)
            y += 5f
        }
    }

    private fun drawEmptyMap(canvas: Canvas) {
        canvas.drawText("Waiting for WiFi init...", pad, 40f, textPaint)
    }
}