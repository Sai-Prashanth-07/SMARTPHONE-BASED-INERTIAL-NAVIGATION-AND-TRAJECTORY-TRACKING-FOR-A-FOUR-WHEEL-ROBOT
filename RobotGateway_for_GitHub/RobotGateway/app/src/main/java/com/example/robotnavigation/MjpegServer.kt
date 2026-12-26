package com.example.robotnavigation

import android.util.Log
import java.io.BufferedOutputStream
import java.net.ServerSocket
import java.net.Socket
import java.net.InetSocketAddress
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.Semaphore

class MjpegServer(
    private val port: Int = 8080,
    private val frameProvider: () -> ByteArray?,
    private val onCameraSwitch: (Boolean) -> Unit
) {

    @Volatile
    private var running = false

    private var serverSocket: ServerSocket? = null

    private val clients =
        ConcurrentHashMap.newKeySet<Socket>()

    private val clientSlots = Semaphore(3)

    @Synchronized
    fun start() {

        if (running) return

        running = true

        Thread {

            try {

                val listener = ServerSocket()

                synchronized(this) {

                    if (!running) {
                        listener.close()
                        return@Thread
                    }

                    serverSocket = listener
                }

                listener.reuseAddress = true

                listener.bind(
                    InetSocketAddress("0.0.0.0", port)
                )

                Log.d(
                    "RobotMjpeg",
                    "MJPEG server started on port $port"
                )

                while (running) {

                    val client = listener.accept()

                    if (!clientSlots.tryAcquire()) {

                        client.close()
                        continue
                    }

                    synchronized(this) {

                        if (!running) {

                            client.close()
                            clientSlots.release()
                            return@Thread
                        }

                        clients.add(client)
                    }

                    Thread {

                        try {

                            handleClient(client)

                        } finally {

                            clients.remove(client)
                            clientSlots.release()

                            try {
                                client.close()
                            } catch (_: Exception) {
                            }
                        }

                    }.start()
                }

            } catch (e: Exception) {

                if (running) {

                    Log.e(
                        "RobotMjpeg",
                        "Server error",
                        e
                    )
                }

            } finally {

                stop()
            }

        }.start()
    }

    private fun handleClient(client: Socket) {

        try {

            client.soTimeout = 3000

            val reader =
                client.getInputStream().bufferedReader()

            val requestLine =
                reader.readLine() ?: return

            val parts = requestLine.split(' ')

            if (parts.size < 2) return

            val method = parts[0]

            val url = parts[1]

            val path = url.substringBefore('?')

            val query = url.substringAfter('?', "")
            // Consume HTTP request headers
            for (i in 0 until 100) {

                val line = reader.readLine() ?: return

                if (line.isEmpty()) break
            }

            val output = BufferedOutputStream(
                client.getOutputStream()
            )

            when {

                method == "GET" && path == "/video" -> {
                    streamVideo(output)
                }

                method == "GET" && path == "/shot.jpg" -> {
                    sendSnapshot(output)
                }
                method == "GET" && path == "/settings/ffc" -> {

                    when (query) {

                        "set=on" -> {

                            onCameraSwitch(true)

                            sendText(
                                output,
                                "202 Accepted",
                                "Front camera requested"
                            )
                        }

                        "set=off" -> {

                            onCameraSwitch(false)

                            sendText(
                                output,
                                "202 Accepted",
                                "Rear camera requested"
                            )
                        }

                        else -> {

                            sendText(
                                output,
                                "400 Bad Request",
                                "Invalid camera selection"
                            )
                        }
                    }
                }
                else -> {

                    output.write(
                        (
                                "HTTP/1.0 404 Not Found\r\n" +
                                        "Content-Length: 0\r\n" +
                                        "Connection: close\r\n\r\n"
                                ).toByteArray()
                    )

                    output.flush()
                }
            }

        } catch (e: Exception) {

            Log.d(
                "RobotMjpeg",
                "Client disconnected: ${e.message}"
            )
        }
    }

    // Continuous MJPEG stream
    private fun streamVideo(
        output: BufferedOutputStream
    ) {

        val response =
            "HTTP/1.0 200 OK\r\n" +
                    "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n" +
                    "Cache-Control: no-store, no-cache\r\n" +
                    "Connection: close\r\n\r\n"

        output.write(response.toByteArray())
        output.flush()

        var lastFrame: ByteArray? = null

        var lastFrameTime =
            System.currentTimeMillis()

        while (running) {

            val jpeg = frameProvider()

            if (
                jpeg != null &&
                jpeg.isNotEmpty() &&
                jpeg !== lastFrame
            ) {

                val header =
                    "--frame\r\n" +
                            "Content-Type: image/jpeg\r\n" +
                            "Content-Length: ${jpeg.size}\r\n\r\n"

                output.write(header.toByteArray())

                output.write(jpeg)

                output.write("\r\n".toByteArray())

                output.flush()

                lastFrame = jpeg

                lastFrameTime =
                    System.currentTimeMillis()

            } else {

                // Disconnect if camera frames stop arriving
                if (
                    System.currentTimeMillis() -
                    lastFrameTime > 5000
                ) break

                Thread.sleep(30)
            }
        }
    }

    // Single JPEG image for testing
    private fun sendSnapshot(
        output: BufferedOutputStream
    ) {

        val jpeg = frameProvider()

        if (jpeg == null) {

            output.write(
                (
                        "HTTP/1.0 503 Service Unavailable\r\n" +
                                "Content-Length: 0\r\n" +
                                "Connection: close\r\n\r\n"
                        ).toByteArray()
            )

        } else {

            val header =
                "HTTP/1.0 200 OK\r\n" +
                        "Content-Type: image/jpeg\r\n" +
                        "Content-Length: ${jpeg.size}\r\n" +
                        "Cache-Control: no-store\r\n" +
                        "Connection: close\r\n\r\n"

            output.write(header.toByteArray())

            output.write(jpeg)
        }

        output.flush()
    }

    @Synchronized
    fun stop() {

        running = false

        try {
            serverSocket?.close()
        } catch (_: Exception) {
        }

        serverSocket = null

        clients.forEach { client ->

            try {
                client.close()
            } catch (_: Exception) {
            }
        }

        clients.clear()
    }
}
private fun sendText(
    output: BufferedOutputStream,
    status: String,
    message: String
) {

    val body = message.toByteArray(Charsets.UTF_8)

    val header =
        "HTTP/1.0 $status\r\n" +
                "Content-Type: text/plain; charset=utf-8\r\n" +
                "Content-Length: ${body.size}\r\n" +
                "Connection: close\r\n\r\n"

    output.write(header.toByteArray())

    output.write(body)

    output.flush()
}