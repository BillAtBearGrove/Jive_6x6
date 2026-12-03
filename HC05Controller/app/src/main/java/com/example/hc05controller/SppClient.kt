package com.example.hc05controller

import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothSocket
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.coroutineScope
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.io.IOException
import java.util.UUID

/** Standard Serial Port Profile UUID used by the HC-05 / HC-06. */
private val SPP_UUID: UUID = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB")

/** How long a final message (e.g. stop) gets to go out before the socket is closed. */
private const val FINAL_FLUSH_MS = 150L

sealed interface ConnState {
    data object Disconnected : ConnState
    data class Connecting(val name: String) : ConnState
    data class Connected(val name: String) : ConnState
    data class Failed(val message: String) : ConnState
}

@SuppressLint("MissingPermission")
fun BluetoothDevice.safeName(): String =
    try {
        name
    } catch (e: SecurityException) {
        null
    } ?: address

/**
 * Classic Bluetooth (RFCOMM / SPP) client.
 * Each connection has its own outgoing queue, drained by one writer coroutine. Incoming bytes are
 * split into lines on '\n' ('\r' is ignored) and published on [lines].
 * Uses its own scope so a final stop message can still go out while the screen is being torn down.
 */
@SuppressLint("MissingPermission")
class SppClient(private val adapter: BluetoothAdapter?) {

    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)

    private val _state = MutableStateFlow<ConnState>(ConnState.Disconnected)
    val state: StateFlow<ConnState> = _state.asStateFlow()

    private val _lines = MutableSharedFlow<String>(extraBufferCapacity = 256)
    val lines: SharedFlow<String> = _lines.asSharedFlow()

    @Volatile private var socket: BluetoothSocket? = null
    @Volatile private var outbox: Channel<ByteArray>? = null
    private var session: Job? = null

    val isConnected: Boolean get() = _state.value is ConnState.Connected

    fun connect(device: BluetoothDevice) {
        disconnect()
        val name = device.safeName()
        _state.value = ConnState.Connecting(name)

        session = scope.launch {
            val s = try {
                open(device)
            } catch (e: Exception) {
                if (isActive) {
                    _state.value = ConnState.Failed("Couldn't connect to $name. Is it powered and in range?")
                }
                return@launch
            }
            if (!isActive) {
                closeQuietly(s)
                return@launch
            }

            val ch = Channel<ByteArray>(Channel.UNLIMITED)
            socket = s
            outbox = ch
            _state.value = ConnState.Connected(name)

            try {
                coroutineScope {
                    launch { writeLoop(s, ch) }
                    readLoop(s) // blocks until the stream ends or the socket is closed
                    throw IOException("Stream closed")
                }
            } catch (e: CancellationException) {
                throw e
            } catch (e: Exception) {
                // If socket was cleared, the user disconnected on purpose; otherwise the link dropped.
                if (socket === s) _state.value = ConnState.Failed("Connection to $name lost")
            } finally {
                closeQuietly(s)
                if (socket === s) {
                    socket = null
                    outbox = null
                }
            }
        }
    }

    /**
     * Closes the connection. If [finalMessage] is given it is queued behind anything already
     * pending and the socket is closed shortly after, so it has time to go out.
     */
    fun disconnect(finalMessage: String? = null) {
        val s = socket
        val ch = outbox
        val job = session
        socket = null
        outbox = null
        session = null
        _state.value = ConnState.Disconnected

        if (s != null && ch != null && job != null && !finalMessage.isNullOrEmpty()) {
            ch.trySend(finalMessage.toByteArray(Charsets.US_ASCII))
            scope.launch {
                delay(FINAL_FLUSH_MS)
                job.cancel()
                closeQuietly(s)
            }
        } else {
            job?.cancel()
            closeQuietly(s) // unblocks any pending read
        }
    }

    fun send(text: String) {
        if (isConnected) outbox?.trySend(text.toByteArray(Charsets.US_ASCII))
    }

    private fun open(device: BluetoothDevice): BluetoothSocket {
        try {
            adapter?.cancelDiscovery() // discovery slows connections down
        } catch (e: SecurityException) {
            // needs BLUETOOTH_SCAN on Android 12+, which we don't request; harmless to skip
        }

        val primary = device.createRfcommSocketToServiceRecord(SPP_UUID)
        val primaryError = try {
            primary.connect()
            return primary
        } catch (e: IOException) {
            closeQuietly(primary)
            e
        }

        // Fallback many HC-05 setups need: connect straight to RFCOMM channel 1.
        return try {
            val method = device.javaClass.getMethod("createRfcommSocket", Int::class.javaPrimitiveType)
            val fallback = method.invoke(device, 1) as BluetoothSocket
            try {
                fallback.connect()
            } catch (e: IOException) {
                closeQuietly(fallback)
                throw e
            }
            fallback
        } catch (e: Exception) {
            throw primaryError
        }
    }

    private suspend fun writeLoop(s: BluetoothSocket, ch: Channel<ByteArray>) {
        val out = s.outputStream
        try {
            for (msg in ch) {
                out.write(msg)
                out.flush()
            }
        } catch (e: IOException) {
            closeQuietly(s) // makes the blocked read fail too, ending the session
            throw e
        }
    }

    private fun readLoop(s: BluetoothSocket) {
        val input = s.inputStream
        val buf = ByteArray(256)
        val line = StringBuilder()
        while (true) {
            val n = input.read(buf)
            if (n < 0) return
            for (i in 0 until n) {
                when (val c = (buf[i].toInt() and 0xFF).toChar()) {
                    '\n' -> {
                        _lines.tryEmit(line.toString())
                        line.clear()
                    }
                    '\r' -> Unit
                    else -> if (line.length < 200) line.append(c)
                }
            }
        }
    }

    private fun closeQuietly(s: BluetoothSocket?) {
        try {
            s?.close()
        } catch (e: IOException) {
            // ignore
        }
    }
}
