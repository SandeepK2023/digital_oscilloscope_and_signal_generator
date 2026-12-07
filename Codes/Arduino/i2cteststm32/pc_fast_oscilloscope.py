"""
================================================================================
High-Speed PC Oscilloscope & Signal Generator Client (Python)
Companion for STM32G0B1 DSO Firmware
================================================================================
Features:
  - Connects to STM32 at up to 2 Mbaud (115200, 921600, 1000000, 2000000)
  - Real-time framed binary stream decoding (2 bytes/sample, 50k-100k SPS)
  - Live animated oscilloscope display with Matplotlib
  - Live measurements: Vmin, Vmax, Vpp, Vavg, Sample Rate (kSPS)
  - Interactive keyboard shortcuts to control frequency, waveform, and gain
================================================================================
"""

import sys
import time
import threading
import serial
import serial.tools.list_ports
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# Configure default serial settings
DEFAULT_PORT = "COM3"  # Change to your USB-UART adapter COM port
DEFAULT_BAUD = 1000000 # 1 Mbaud (or 921600 / 115200 / 2000000)

BUFFER_SIZE = 2048
samples = np.full(BUFFER_SIZE, 2048, dtype=np.uint16)
sample_lock = threading.Lock()
running = True
total_samples_received = 0
last_rate_time = time.time()
current_sps = 0.0

def serial_reader(ser):
    global samples, total_samples_received, last_rate_time, current_sps, running

    # Switch STM32 to binary streaming mode
    time.sleep(0.5)
    ser.write(b"bin\r\n")
    ser.flush()

    sync_state = 0
    msb_data = 0
    local_buf = []

    sample_counter = 0
    t0 = time.time()

    while running:
        try:
            raw = ser.read(ser.in_waiting or 1)
            if not raw:
                continue

            for byte in raw:
                if byte & 0x80:
                    # Sync Byte (MSB): Bit 7 is 1
                    msb_data = (byte & 0x3F) << 6
                    sync_state = 1
                elif sync_state == 1:
                    # Data Byte (LSB): Bit 7 is 0
                    sample = msb_data | (byte & 0x3F)
                    local_buf.append(sample)
                    sync_state = 0
                    sample_counter += 1

            if len(local_buf) >= 64:
                with sample_lock:
                    n = len(local_buf)
                    if n >= BUFFER_SIZE:
                        samples[:] = local_buf[-BUFFER_SIZE:]
                    else:
                        samples[:-n] = samples[n:]
                        samples[-n:] = local_buf
                local_buf.clear()

            now = time.time()
            if now - t0 >= 1.0:
                current_sps = sample_counter / (now - t0)
                sample_counter = 0
                t0 = now

        except Exception as e:
            if running:
                print(f"[Serial Error] {e}")
            break

def main():
    ports = [p.device for p in serial.tools.list_ports.comports()]
    print("Available serial ports:", ports)
    port = DEFAULT_PORT if DEFAULT_PORT in ports else (ports[0] if ports else "COM3")
    baud = DEFAULT_BAUD

    if len(sys.argv) > 1:
        port = sys.argv[1]
    if len(sys.argv) > 2:
        baud = int(sys.argv[2])

    print(f"Connecting to {port} @ {baud} baud...")
    try:
        ser = serial.Serial(port, baud, timeout=0.1)
    except Exception as e:
        print(f"Failed to open port {port}: {e}")
        print("Please specify port: python pc_fast_oscilloscope.py <COM_PORT> [BAUD]")
        return

    reader_thread = threading.Thread(target=serial_reader, args=(ser,), daemon=True)
    reader_thread.start()

    # Setup Plot
    fig, ax = plt.subplots(figsize=(10, 5))
    fig.canvas.manager.set_window_title(f"STM32 DSO Oscilloscope - {port} @ {baud} bps")
    plt.subplots_adjust(bottom=0.15)

    x = np.arange(BUFFER_SIZE)
    line, = ax.plot(x, samples * (3.3 / 4095.0), lw=1.5, color='#00ff88')
    ax.set_facecolor('#1a1a1a')
    fig.patch.set_facecolor('#111111')
    ax.grid(True, color='#333333', linestyle='--')
    ax.set_ylim(-0.2, 3.5)
    ax.set_xlim(0, BUFFER_SIZE)
    ax.set_ylabel("Voltage (V)", color='white')
    ax.tick_params(colors='white')

    status_text = ax.text(0.02, 0.95, "", transform=ax.transAxes, color='#ffff00',
                          fontsize=10, verticalalignment='top',
                          bbox=dict(boxstyle='round', facecolor='#222222', alpha=0.8))

    def update(frame):
        with sample_lock:
            y_raw = samples.copy()
        y_volts = y_raw * (3.3 / 4095.0)
        line.set_ydata(y_volts)

        vmin = np.min(y_volts)
        vmax = np.max(y_volts)
        vpp = vmax - vmin
        vavg = np.mean(y_volts)

        status_text.set_text(
            f"Rate: {current_sps/1000.0:0.1f} kSPS | Vpp: {vpp:0.2f} V | Vavg: {vavg:0.2f} V | Vmin: {vmin:0.2f} V | Vmax: {vmax:0.2f} V\n"
            f"Keys: [S]ine [T]riangle [Q]Square [+]FreqUp [-]FreqDown [1-4]Gain [A]mp"
        )
        return line, status_text

    def on_key(event):
        cmd = None
        if event.key in ['s', 'S']: cmd = b"sine\r\n"
        elif event.key in ['t', 'T']: cmd = b"tri\r\n"
        elif event.key in ['q', 'Q']: cmd = b"sq\r\n"
        elif event.key == '+': cmd = b"+\r\n"
        elif event.key == '-': cmd = b"-\r\n"
        elif event.key == '*': cmd = b"*\r\n"
        elif event.key == '/': cmd = b"/\r\n"
        elif event.key in ['1', '2', '3', '4']:
            gain = int(event.key) - 1
            cmd = f"gain {gain}\r\n".encode()

        if cmd and ser.is_open:
            ser.write(cmd)
            ser.flush()

    fig.canvas.mpl_connect('key_press_event', on_key)
    ani = animation.FuncAnimation(fig, update, interval=25, blit=True)

    try:
        plt.show()
    finally:
        global running
        running = False
        ser.close()
        print("Closed serial port.")

if __name__ == "__main__":
    main()
