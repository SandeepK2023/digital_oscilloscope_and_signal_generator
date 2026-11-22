"""
==============================================================================
Digital Oscilloscope & Signal Acquisition PC GUI
------------------------------------------------------------------------------
Receives framed packets over USB / Virtual COM Port from STM32 and renders
real-time waveforms with live voltage/frequency measurements.
==============================================================================
"""

import sys
import time
import struct
import threading
import numpy as np
import tkinter as tk
from tkinter import ttk, messagebox
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.pyplot as plt

try:
    import serial
    import serial.tools.list_ports
    SERIAL_AVAILABLE = True
except ImportError:
    SERIAL_AVAILABLE = False

SYNC_HEADER = bytes([0xAA, 0x55])
END_MARKER = bytes([0x55, 0xAA])

def calculate_checksum(payload_bytes: bytes) -> int:
    return sum(payload_bytes) & 0xFFFF

class OscilloscopeApp:
    def __init__(self, root):
        self.root = root
        self.root.title("STM32 Digital Oscilloscope - Live USB Stream")
        self.root.geometry("1100x720")
        self.root.configure(bg="#121212")

        # Serial / Data state
        self.serial_port = None
        self.is_connected = False
        self.rx_thread = None
        self.running = True
        
        self.rx_buffer = bytearray()
        self.latest_voltages = np.zeros(512)
        self.latest_frame_idx = 0
        self.fps_counter = 0
        self.last_fps_time = time.time()
        self.current_fps = 0
        self.total_frames = 0
        self.dropped_frames = 0
        self.last_seq = None

        self._build_ui()
        self._start_plot_timer()

    def _build_ui(self):
        # Top Control Bar
        control_frame = tk.Frame(self.root, bg="#1e1e1e", padx=10, pady=8)
        control_frame.pack(fill=tk.X, side=tk.TOP)

        # Port selection
        tk.Label(control_frame, text="COM Port:", fg="#ffffff", bg="#1e1e1e", font=("Segoe UI", 10)).pack(side=tk.LEFT, padx=(0, 5))
        self.port_combo = ttk.Combobox(control_frame, width=12)
        self.port_combo.pack(side=tk.LEFT, padx=(0, 10))
        self._refresh_ports()

        # Refresh button
        tk.Button(control_frame, text="↻ Refresh", command=self._refresh_ports, bg="#2d2d2d", fg="#ffffff", relief=tk.FLAT, font=("Segoe UI", 9)).pack(side=tk.LEFT, padx=(0, 10))

        # Baud Rate
        tk.Label(control_frame, text="Baud Rate:", fg="#ffffff", bg="#1e1e1e", font=("Segoe UI", 10)).pack(side=tk.LEFT, padx=(0, 5))
        self.baud_combo = ttk.Combobox(control_frame, width=10, values=["9600", "115200", "921600", "2000000"], state="readonly")
        self.baud_combo.set("9600")
        self.baud_combo.pack(side=tk.LEFT, padx=(0, 15))

        # Connect Button
        self.btn_connect = tk.Button(control_frame, text="Connect", command=self._toggle_connect, bg="#00aa44", fg="#ffffff", font=("Segoe UI", 10, "bold"), width=12, relief=tk.FLAT)
        self.btn_connect.pack(side=tk.LEFT, padx=(0, 10))

        # Sim Mode Button
        self.sim_mode = tk.BooleanVar(value=False)
        self.chk_sim = tk.Checkbutton(control_frame, text="Demo Signal Generator", variable=self.sim_mode, command=self._on_sim_toggle, bg="#1e1e1e", fg="#00ffff", selectcolor="#2d2d2d", activebackground="#1e1e1e", activeforeground="#00ffff", font=("Segoe UI", 10))
        self.chk_sim.pack(side=tk.LEFT, padx=(10, 0))

        # Main Layout (Plot on Left, Measurements on Right)
        body_frame = tk.Frame(self.root, bg="#121212")
        body_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        # Plot Canvas
        plot_frame = tk.Frame(body_frame, bg="#181818", bd=1, relief=tk.SOLID)
        plot_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.fig, self.ax = plt.subplots(figsize=(7, 5), facecolor="#181818")
        self.ax.set_facecolor("#0a0a0a")
        self.ax.set_ylim(-0.2, 3.5)
        self.ax.set_xlim(0, 512)
        self.ax.grid(True, color="#252525", linestyle="--", linewidth=0.7)
        self.ax.set_xlabel("Sample Index", color="#888888")
        self.ax.set_ylabel("Voltage (V)", color="#888888")
        self.ax.tick_params(colors="#888888")
        for spine in self.ax.spines.values():
            spine.set_color("#333333")

        self.line, = self.ax.plot(np.zeros(512), color="#00ff88", lw=1.8, label="ADC Channel 0")
        self.ax.legend(loc="upper right", facecolor="#181818", edgecolor="#333333", labelcolor="#00ff88")

        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_frame)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Sidebar for Measurements & Stats
        sidebar = tk.Frame(body_frame, bg="#1e1e1e", width=260, padx=15, pady=15)
        sidebar.pack(side=tk.RIGHT, fill=tk.Y, padx=(10, 0))
        sidebar.pack_propagate(False)

        tk.Label(sidebar, text="MEASUREMENTS", fg="#00e5ff", bg="#1e1e1e", font=("Segoe UI", 12, "bold")).pack(anchor=tk.W, pady=(0, 15))

        self.lbl_vmax = self._make_stat_row(sidebar, "Vmax:", "0.00 V")
        self.lbl_vmin = self._make_stat_row(sidebar, "Vmin:", "0.00 V")
        self.lbl_vpp  = self._make_stat_row(sidebar, "Vpp (Pk-Pk):", "0.00 V")
        self.lbl_vrms = self._make_stat_row(sidebar, "Vrms:", "0.00 V")
        self.lbl_freq = self._make_stat_row(sidebar, "Est. Freq:", "0.00 Hz")

        ttk.Separator(sidebar, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=15)

        tk.Label(sidebar, text="DIAGNOSTICS", fg="#ffaa00", bg="#1e1e1e", font=("Segoe UI", 12, "bold")).pack(anchor=tk.W, pady=(0, 15))

        self.lbl_fps    = self._make_stat_row(sidebar, "Frame Rate:", "0 FPS")
        self.lbl_frames = self._make_stat_row(sidebar, "Frames Rx:", "0")
        self.lbl_drops  = self._make_stat_row(sidebar, "Dropped:", "0")
        self.lbl_status = self._make_stat_row(sidebar, "Link State:", "Disconnected")

        ttk.Separator(sidebar, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=15)

        tk.Label(sidebar, text="CONTROLS", fg="#00e5ff", bg="#1e1e1e", font=("Segoe UI", 12, "bold")).pack(anchor=tk.W, pady=(0, 10))

        # Run/Hold button
        self.is_held = False
        self.btn_hold = tk.Button(sidebar, text="⏸ Freeze / Hold", command=self._toggle_hold, bg="#333333", fg="#ffffff", font=("Segoe UI", 9, "bold"), relief=tk.FLAT)
        self.btn_hold.pack(fill=tk.X, pady=4)

        # Export CSV button
        self.btn_export = tk.Button(sidebar, text="💾 Export CSV Data", command=self._export_csv, bg="#0066cc", fg="#ffffff", font=("Segoe UI", 9, "bold"), relief=tk.FLAT)
        self.btn_export.pack(fill=tk.X, pady=4)

    def _toggle_hold(self):
        self.is_held = not self.is_held
        if self.is_held:
            self.btn_hold.config(text="▶ Resume Stream", bg="#ff8800")
        else:
            self.btn_hold.config(text="⏸ Freeze / Hold", bg="#333333")

    def _export_csv(self):
        import csv
        from tkinter import filedialog
        if len(self.latest_voltages) == 0:
            messagebox.showwarning("Warning", "No waveform data available to export!")
            return
        filepath = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV files", "*.csv"), ("All files", "*.*")])
        if filepath:
            with open(filepath, "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["Sample_Index", "Voltage_V"])
                for i, v in enumerate(self.latest_voltages):
                    writer.writerow([i, f"{v:.4f}"])
            messagebox.showinfo("Export Success", f"Saved {len(self.latest_voltages)} samples to:\n{filepath}")

    def _make_stat_row(self, parent, label_text, default_val):
        row = tk.Frame(parent, bg="#1e1e1e")
        row.pack(fill=tk.X, pady=4)
        tk.Label(row, text=label_text, fg="#aaaaaa", bg="#1e1e1e", font=("Segoe UI", 10)).pack(side=tk.LEFT)
        val_lbl = tk.Label(row, text=default_val, fg="#ffffff", bg="#1e1e1e", font=("Segoe UI", 10, "bold"))
        val_lbl.pack(side=tk.RIGHT)
        return val_lbl

    def _refresh_ports(self):
        virtual_presets = ["CNCB0", "CNCA0", "COM1", "COM2"]
        detected = []
        if SERIAL_AVAILABLE:
            detected = [port.device for port in serial.tools.list_ports.comports()]
        
        # Combine unique ports
        all_ports = list(dict.fromkeys(detected + virtual_presets))
        self.port_combo["values"] = all_ports
        if not self.port_combo.get() and all_ports:
            self.port_combo.set(all_ports[0])

    def _toggle_connect(self):
        if not self.is_connected:
            port = self.port_combo.get()
            if not port or port == "pyserial missing":
                messagebox.showwarning("Port Error", "Please select a valid COM port or enable Demo Signal Generator.")
                return
            try:
                baud = int(self.baud_combo.get())
                self.serial_port = serial.Serial(port, baud, timeout=0.1)
                self.is_connected = True
                self.btn_connect.config(text="Disconnect", bg="#cc3300")
                self.lbl_status.config(text="Connected", fg="#00ff88")
                self.rx_thread = threading.Thread(target=self._serial_read_loop, daemon=True)
                self.rx_thread.start()
            except Exception as e:
                messagebox.showerror("Connection Error", str(e))
        else:
            self.is_connected = False
            if self.serial_port and self.serial_port.is_open:
                self.serial_port.close()
            self.btn_connect.config(text="Connect", bg="#00aa44")
            self.lbl_status.config(text="Disconnected", fg="#aaaaaa")

    def _on_sim_toggle(self):
        if self.sim_mode.get():
            self.lbl_status.config(text="Demo Mode", fg="#00ffff")
        else:
            if not self.is_connected:
                self.lbl_status.config(text="Disconnected", fg="#aaaaaa")

    def _serial_read_loop(self):
        text_buffer = ""
        while self.running and self.is_connected:
            try:
                data = self.serial_port.read(1024)
                if data:
                    # 1. Check for text-framed lines (e.g., 2693,2698,2664...; or $WAVE:...)
                    try:
                        text_chunk = data.decode('utf-8', errors='ignore')
                        text_buffer += text_chunk
                        while ';' in text_buffer or '\n' in text_buffer:
                            # Split by delimiter (; or \n)
                            delim = ';' if ';' in text_buffer else '\n'
                            line, text_buffer = text_buffer.split(delim, 1)
                            line = line.replace('$WAVE:', '').strip(' \r\n,')
                            if ',' in line:
                                parts = [int(p) for p in line.split(',') if p.strip().isdigit()]
                                if len(parts) >= 8:
                                    self.latest_voltages = (np.array(parts, dtype=np.float64) * 3.3) / 4095.0
                                    self.total_frames += 1
                                    self.fps_counter += 1
                                    self.latest_frame_idx = self.total_frames
                    except Exception:
                        pass

                    # 2. Also support binary framed packets
                    self._parse_incoming_bytes(data)
            except Exception:
                break

    def _parse_incoming_bytes(self, data: bytes):
        self.rx_buffer.extend(data)
        while len(self.rx_buffer) >= 10:
            sync_idx = self.rx_buffer.find(SYNC_HEADER)
            if sync_idx == -1:
                self.rx_buffer = self.rx_buffer[-1:]
                break
            if sync_idx > 0:
                del self.rx_buffer[:sync_idx]

            if len(self.rx_buffer) < 6:
                break

            frame_idx, payload_len = struct.unpack_from('<HH', self.rx_buffer, 2)
            total_packet_len = 6 + payload_len + 4

            if len(self.rx_buffer) < total_packet_len:
                break

            payload = bytes(self.rx_buffer[6:6 + payload_len])
            checksum_rx, = struct.unpack_from('<H', self.rx_buffer, 6 + payload_len)
            end_marker = bytes(self.rx_buffer[6 + payload_len + 2: total_packet_len])

            del self.rx_buffer[:total_packet_len]

            if end_marker == END_MARKER and calculate_checksum(payload) == checksum_rx:
                raw_samples = np.frombuffer(payload, dtype=np.uint16)
                self.latest_voltages = (raw_samples * 3.3) / 4095.0
                self.latest_frame_idx = frame_idx
                self.total_frames += 1
                self.fps_counter += 1

                if self.last_seq is not None:
                    expected = (self.last_seq + 1) & 0xFFFF
                    if frame_idx != expected:
                        self.dropped_frames += (frame_idx - expected) & 0xFFFF
                self.last_seq = frame_idx

    def _start_plot_timer(self):
        self._update_plot()

    def _update_plot(self):
        if self.is_held:
            self.root.after(50, self._update_plot)
            return

        if self.sim_mode.get():
            # Generate demo sine waveform with noise
            t = time.time()
            idx = np.arange(512)
            self.latest_voltages = 1.65 + 1.2 * np.sin(2 * np.pi * 5 * (idx / 512.0) + t * 10) + np.random.normal(0, 0.02, 512)
            self.total_frames += 1
            self.fps_counter += 1

        voltages = self.latest_voltages
        if len(voltages) > 0:
            self.line.set_xdata(np.arange(len(voltages)))
            self.line.set_ydata(voltages)
            self.ax.set_xlim(0, len(voltages))
            self.canvas.draw_idle()

            # Compute measurements
            vmax = np.max(voltages)
            vmin = np.min(voltages)
            vpp = vmax - vmin
            vrms = np.sqrt(np.mean(voltages**2))

            # Estimate Frequency via Zero-crossing
            v_centered = voltages - np.mean(voltages)
            zero_crosses = np.where(np.diff(np.signbit(v_centered)))[0]
            if len(zero_crosses) >= 2:
                avg_period_samples = np.mean(np.diff(zero_crosses)) * 2
                # Assuming ~100 kSPS sampling rate
                est_freq = (100000.0 / avg_period_samples) if avg_period_samples > 0 else 0
            else:
                est_freq = 0.0

            # Update Labels
            self.lbl_vmax.config(text=f"{vmax:.2f} V")
            self.lbl_vmin.config(text=f"{vmin:.2f} V")
            self.lbl_vpp.config(text=f"{vpp:.2f} V")
            self.lbl_vrms.config(text=f"{vrms:.2f} V")
            self.lbl_freq.config(text=f"{est_freq:.1f} Hz" if est_freq > 0 else "-- Hz")

        # FPS update every 1 second
        now = time.time()
        if now - self.last_fps_time >= 1.0:
            self.current_fps = self.fps_counter
            self.fps_counter = 0
            self.last_fps_time = now
            self.lbl_fps.config(text=f"{self.current_fps} FPS")
            self.lbl_frames.config(text=str(self.total_frames))
            self.lbl_drops.config(text=str(self.dropped_frames))

        self.root.after(30, self._update_plot)

    def on_close(self):
        self.running = False
        self.is_connected = False
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()
        self.root.destroy()

def main():
    root = tk.Tk()
    app = OscilloscopeApp(root)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    root.mainloop()

if __name__ == "__main__":
    main()
