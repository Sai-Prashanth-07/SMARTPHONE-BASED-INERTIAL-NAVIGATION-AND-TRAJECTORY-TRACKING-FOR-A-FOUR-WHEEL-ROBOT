package com.example.robotnavigation

import java.util.Locale
import java.util.UUID
import kotlin.math.cos
import kotlin.math.pow
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Mode 1: the position the phone itself reports, unfiltered.
 *
 * Every fix is passed on exactly as received, only converted from degrees to
 * metres from the first fix. Nothing here reads from or writes to the INS
 * engine, so the two estimates stay independent and can be compared.
 */
class PhoneGps {

    private class Fix(
        val source: String, val timeNs: Long,
        val latitude: Double, val longitude: Double,
        val accuracyM: Double, val speedMps: Double,
        val eastM: Double, val northM: Double
    )

    private var session = UUID.randomUUID().toString()
    private var originLat = Double.NaN
    private var originLon = Double.NaN
    private var fix: Fix? = null

    @Synchronized fun reset() {
        session = UUID.randomUUID().toString()
        originLat = Double.NaN
        originLon = Double.NaN
        fix = null
    }

    /** "Fused" is what map apps show. The others serve phones without it. */
    private fun rank(source: String) = when (source) {
        "Fused" -> 3
        "GNSS" -> 2
        else -> 1
    }

    @Synchronized fun offer(
        source: String, timeNs: Long, latitude: Double, longitude: Double,
        accuracyM: Double, speedMps: Double
    ): Boolean {
        if (!latitude.isFinite() || latitude !in -90.0..90.0 ||
            !longitude.isFinite() || longitude !in -180.0..180.0) return false
        val old = fix
        if (old != null) {
            if (timeNs <= old.timeNs) return false
            // Do not hop between providers while the better one is alive.
            if (rank(source) < rank(old.source) &&
                timeNs - old.timeNs < 15_000_000_000L) return false
        }
        if (!originLat.isFinite()) {
            originLat = latitude
            originLon = longitude
        }
        // Local tangent plane on the WGS84 ellipsoid.
        val phi = Math.toRadians(originLat)
        val w = 1.0 - 0.00669437999014 * sin(phi).pow(2)
        val east = Math.toRadians(longitude - originLon) * 6378137.0 * cos(phi) / sqrt(w)
        val north = Math.toRadians(latitude - originLat) * 6335439.327 / w.pow(1.5)
        fix = Fix(
            source, timeNs, latitude, longitude,
            if (accuracyM.isFinite() && accuracyM >= 0.0) accuracyM.coerceAtMost(99999.0) else -1.0,
            if (speedMps.isFinite()) speedMps.coerceIn(0.0, 10.0) else 0.0,
            east, north
        )
        return true
    }

    /** Usable fix. An old one still counts, as phones report rarely at rest. */
    private fun usable(nowNs: Long): Fix? =
        fix?.takeIf { nowNs - it.timeNs < 30_000_000_000L }

    private fun block(f: Fix, nowNs: Long) = String.format(
        Locale.US,
        "\"gps\":{\"east_m\":%.4f,\"north_m\":%.4f,\"accuracy_m\":%.2f,\"age_ms\":%d,\"source\":\"%s\"}",
        f.eastM, f.northM, f.accuracyM, maxOf(0L, (nowNs - f.timeNs) / 1_000_000L), f.source
    )

    /** Mode 2 packet: the INS message untouched, plus the GPS position. */
    @Synchronized fun addTo(insJson: String, nowNs: Long): String {
        val f = usable(nowNs) ?: return insJson
        return insJson.dropLast(1) + "," + block(f, nowNs) + "}"
    }

    /** Mode 1 packet: GPS is the position. The INS travels along if it runs. */
    @Synchronized fun packet(nowNs: Long, headingDeg: Double, ins: DashboardNavMessage?): String? {
        val f = usable(nowNs) ?: return null
        val heading = ((headingDeg % 360.0) + 360.0) % 360.0
        val other = if (ins == null) "" else String.format(
            Locale.US, ",\"ins\":{\"east_m\":%.5f,\"north_m\":%.5f}", ins.east_m, ins.north_m
        )
        return String.format(
            Locale.US,
            "{\"timestamp_ns\":%d,\"latitude\":%.7f,\"longitude\":%.7f,\"heading_deg\":%.1f,\"speed_mps\":%.3f," +
                "\"engine\":\"GPS\",\"east_m\":%.4f,\"north_m\":%.4f,\"session\":\"%s\",\"motion\":\"gps\",",
            nowNs, f.latitude, f.longitude, heading, f.speedMps, f.eastM, f.northM, session
        ) + block(f, nowNs) + other + "}"
    }

    @Synchronized fun status(nowNs: Long): String {
        val f = usable(nowNs) ?: return "Phone GPS: waiting for a position. Is Location switched on?"
        return String.format(
            Locale.US, "Phone GPS (%s): %.7f, %.7f | +/- %.1f m | %.1f s old\nE %.2f m | N %.2f m since start",
            f.source, f.latitude, f.longitude, f.accuracyM, (nowNs - f.timeNs) / 1e9, f.eastM, f.northM
        )
    }
}
