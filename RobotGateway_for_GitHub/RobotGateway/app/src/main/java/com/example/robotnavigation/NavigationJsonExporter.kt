package com.example.robotnavigation

import java.io.File
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicReference

// Independent single-slot queues. A blocked filesystem must never delay UDP,
// and neither worker should accumulate a backlog of old sensor readings.
class NavigationJsonExporter(private val directory: File, private val host: String, private val port: Int) {
    private val writer = Executors.newSingleThreadScheduledExecutor()
    private val sender = Executors.newSingleThreadScheduledExecutor()
    private val latestFile = AtomicReference<String?>(null)
    private val latestUdp = AtomicReference<String?>(null)
    @Volatile private var fileStatus = "Waiting for navigation"
    @Volatile private var udpStatus = ""
    val status: String get() = fileStatus + udpStatus
    @Volatile private var closed = false
    private var socket: DatagramSocket? = null
    private var address: InetAddress? = null
    private var count = 0L
    private var previous: String? = null

    init {
        writer.scheduleWithFixedDelay({ writeLatest() }, 0, 10, TimeUnit.MILLISECONDS)
        if (host.isNotBlank()) {
            sender.scheduleWithFixedDelay({ sendLatest() }, 0, 10, TimeUnit.MILLISECONDS)
        }
    }

    private fun sendLatest() {
        val json = latestUdp.getAndSet(null) ?: return
        if (closed) return
        try {
            val target = address ?: InetAddress.getByName(host).also { address = it }
            val udp = socket ?: DatagramSocket().also { socket = it }
            val bytes = json.toByteArray(Charsets.UTF_8)
            if (closed || latestUdp.get()!=null) return
            udp.send(DatagramPacket(bytes,bytes.size,target,port))
            udpStatus = " | UDP sent"
        } catch (e: Exception) {
            udpStatus = " | UDP error: ${e.message}"
            socket?.close()
            socket = null
            address = null
        }
    }

    private fun writeLatest() {
        val json = latestFile.getAndSet(null) ?: return
        try {
            File(directory,"navigation.jsonl").appendText(json+"\n")
            val tmp = File(directory,"navigation.json.tmp")
            tmp.writeText(json)
            if (!tmp.renameTo(File(directory,"navigation.json"))) error("Latest file rename failed")
            count++
            fileStatus = "JSON: $count samples | File OK"
        } catch(e: Exception) {
            fileStatus = "JSON error: ${e.message}"
        }
    }

    @Synchronized fun offer(json: String) {
        if (closed || json==previous) return
        previous = json
        if (host.isNotBlank()) latestUdp.set(json)
        latestFile.set(json)
    }

    @Synchronized fun stop() {
        if (closed) return
        closed = true
        latestUdp.set(null)
        sender.execute { socket?.close() }
        sender.shutdown()
        writer.execute { writeLatest() }
        writer.shutdown()
    }
}
