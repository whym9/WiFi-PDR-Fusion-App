package com.example.pdrdraft

import android.content.Context
import android.os.Environment
import java.io.File
import java.io.FileWriter
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

class ImuCsvLogger(private val context: Context) {

    private var writer: FileWriter? = null
    var currentFile: File? = null
        private set

    fun start() {
        stop()

        val ts = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
        val downloads = Environment.getExternalStoragePublicDirectory(Environment.DIRECTORY_DOWNLOADS)
        currentFile = File(downloads, "imu_run_$ts.csv")

        writer = FileWriter(currentFile, false)
        writer?.append("ts_ns,type,x,y,z\n")
        writer?.flush()
    }

    fun log(tsNs: Long, type: String, x: Float, y: Float, z: Float) {
        writer?.append("$tsNs,$type,$x,$y,$z\n")
    }

    fun flush() {
        writer?.flush()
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