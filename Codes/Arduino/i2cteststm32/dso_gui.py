"""
================================================================================
STM32 Digital Storage Oscilloscope & DDS Signal Generator GUI
Universal Dual-Mode (ASCII + Binary) Real-Time Desktop Interface
With Dynamic X/Y Axis Scale Sliders & Input Calibration
================================================================================
"""

import os
import sys
import time
import math
import threading
from collections import deque
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import serial
import serial.tools.list_ports

# ------------------------------------------------------------------------------
# Color Palette (Modern Dark Theme)
# ------------------------------------------------------------------------------
THEME = {
    "bg_dark":      "#121418",  # Window main background
    "bg_panel":     "#1a1d24",  # Control cards background
    "bg_card":      "#222630",  # Sub-card / group background
    "bg_screen":    "#0a0c10",  # Oscilloscope screen background
    "grid_major":   "#1e2632",  # Major grid reticle lines
    "grid_minor":   "#141922",  # Minor reticle dots/subdivisions
    "axis_center":  "#2e394a",  # Center crosshair axes
    "trace_cyan":   "#00f0ff",  # Waveform trace color (Neon Cyan)
    "trace_glow":   "#005566",  # Waveform glow/trail
    "trigger_gold": "#ffcc00",  # Trigger line (Amber / Gold)
    "zero_ref":     "#5c687a",  # 0V baseline reference
    "text_main":    "#e6edf3",  # Primary text (clean light gray)
    "text_muted":   "#8b949e",  # Secondary labels & units
    "accent_blue":  "#2f81f7",  # Primary interactive accent
    "accent_hover": "#388bfd",
    "btn_active":   "#00f0ff",  # Active toggle indicator
    "success_green":"#2ea043",  # Connected / Run status
    "danger_red":   "#da3633",  # Stop / Disconnected status
    "card_border":  "#2d333b",  # Sleek card borders
}

FONT_FAMILY = "Segoe UI" if sys.platform == "win32" else "Helvetica"


class SerialWorker:
    """Universal threaded serial engine supporting BOTH ASCII and Binary streams."""

    def __init__(self, on_connect_cb, on_disconnect_cb, on_error_cb, on_message_cb):
        self.ser = None
        self.running = False
        self.thread = None
        self.on_connect = on_connect_cb
        self.on_disconnect = on_disconnect_cb
        self.on_error = on_error_cb
        self.on_message = on_message_cb

        # Buffer: circular deque holding raw 12-bit ADC samples (0..4095)
        self.sample_buffer = deque(maxlen=32768)
        self.buf_lock = threading.Lock()

        # Metrics
        self.total_samples = 0
        self.sample_rate_sps = 50000.0  # Initial default: 50 kSPS @ 2,000,000 baud binary stream
        self.baud_rate = 2000000
        self.port_name = ""
        self.detected_mode = "Auto-Detecting"

    def connect(self, port, baud=2000000):
        if self.ser and self.ser.is_open:
            self.disconnect()

        try:
            self.ser = serial.Serial(port, baud, timeout=0.1)
            self.port_name = port
            self.baud_rate = baud
            self.sample_rate_sps = 50000.0 if baud >= 1000000 else 1900.0
            self.running = True

            # Start background reader thread
            self.thread = threading.Thread(target=self._reader_loop, daemon=True)
            self.thread.start()

            # Initialize STM32 into active stream
            time.sleep(0.15)
            self.send_command("\r\nstart\r\n")

            if self.on_connect:
                self.on_connect(port, baud)
            return True
        except Exception as e:
            if self.on_error:
                self.on_error(f"Failed to connect to {port}: {str(e)}")
            return False

    def disconnect(self):
        self.running = False
        if self.ser:
            try:
                self.send_command("\r\nstop\r\n")
                time.sleep(0.05)
                self.ser.close()
            except Exception:
                pass
            self.ser = None

        if self.on_disconnect:
            self.on_disconnect()

    def send_command(self, cmd_str):
        if not self.ser or not self.ser.is_open:
            return False
        try:
            if not cmd_str.endswith("\n"):
                cmd_str += "\r\n"
            data = cmd_str.encode("ascii", errors="ignore")
            # Inter-character pacing (1 ms per byte):
            # Prevents STM32 hardware UART Overrun Error (ORE) at 2 Mbaud during 50 kSPS streaming
            for b in data:
                self.ser.write(bytes([b]))
                time.sleep(0.001)
            self.ser.flush()
            return True
        except Exception as e:
            if self.on_error:
                self.on_error(f"Write error: {str(e)}")
            return False

    def get_samples(self, count):
        """Thread-safe retrieval of the most recent N samples."""
        with self.buf_lock:
            buf_len = len(self.sample_buffer)
            if buf_len == 0:
                return []
            if count > buf_len:
                count = buf_len
            return list(self.sample_buffer)[buf_len - count:]

    def _reader_loop(self):
        """Universal parser: auto-detects and decodes ASCII lines or Framed Binary."""
        has_msb = False
        msb_data = 0
        local_accum = []
        ascii_line_buf = bytearray()
        last_rate_calc = time.time()
        samples_since_rate = 0

        while self.running and self.ser and self.ser.is_open:
            try:
                in_waiting = self.ser.in_waiting
                if in_waiting == 0:
                    time.sleep(0.002)
                    continue

                chunk = self.ser.read(min(in_waiting, 4096))
                if not chunk:
                    continue

                for byte in chunk:
                    # 1. Binary Stream Mode Check (Byte 0 has Bit 7 = 1)
                    if byte & 0x80:
                        self.detected_mode = "Binary (2B/Sample)"
                        msb_data = (byte & 0x3F) << 6
                        has_msb = True
                        ascii_line_buf.clear()
                    elif has_msb:
                        sample = msb_data | (byte & 0x3F)
                        local_accum.append(sample)
                        has_msb = False
                        samples_since_rate += 1

                    # 2. ASCII Stream Mode Check (Numbers / text separated by \r or \n)
                    elif byte == 10 or byte == 13: # \n or \r
                        if len(ascii_line_buf) > 0:
                            line_str = ascii_line_buf.decode('ascii', errors='ignore').strip()
                            ascii_line_buf.clear()
                            if line_str:
                                # Check if line is an integer sample (e.g. "2048")
                                if line_str.isdigit():
                                    val = int(line_str)
                                    if 0 <= val <= 4095:
                                        self.detected_mode = "ASCII Decimal"
                                        local_accum.append(val)
                                        samples_since_rate += 1
                                else:
                                    # Check if line is a float voltage (e.g. "1.650")
                                    try:
                                        f_val = float(line_str)
                                        if 0.0 <= f_val <= 3.35:
                                            self.detected_mode = "ASCII Voltage"
                                            val = int((f_val / 3.3) * 4095.0)
                                            local_accum.append(val)
                                            samples_since_rate += 1
                                    except ValueError:
                                        # Terminal message from STM32 (e.g. "[SigGen] ...")
                                        if self.on_message:
                                            self.on_message(line_str)
                    else:
                        # Append printable ASCII character to line buffer
                        if 32 <= byte <= 126 and len(ascii_line_buf) < 64:
                            ascii_line_buf.append(byte)

                # Push to global sample buffer in batches
                if len(local_accum) >= 16:
                    with self.buf_lock:
                        self.sample_buffer.extend(local_accum)
                        self.total_samples += len(local_accum)
                    local_accum.clear()

                # Calculate Sample Rate (SPS) every 0.5s with smoothing to avoid display jitter
                now = time.time()
                dt = now - last_rate_calc
                if dt >= 0.5:
                    measured_sps = samples_since_rate / dt
                    self.sample_rate_sps = (0.75 * self.sample_rate_sps) + (0.25 * measured_sps)
                    samples_since_rate = 0
                    last_rate_calc = now

            except Exception as e:
                if self.running:
                    if self.on_error:
                        self.on_error(f"Serial read error: {str(e)}")
                    self.disconnect()
                break


class OscilloscopeCanvas(tk.Canvas):
    """Custom high-performance Oscilloscope Screen with dynamic X & Y scaling."""

    def __init__(self, parent, **kwargs):
        super().__init__(parent, bg=THEME["bg_screen"], highlightthickness=1,
                         highlightbackground=THEME["card_border"], **kwargs)

        self.bind("<Configure>", self._on_resize)
        self.width = 600
        self.height = 400

        # Calibration & Scaling Parameters
        # 1.08 Vpp input was showing as 0.26 Vpp -> scale factor = 1.08 / 0.26 = 4.15385
        self.calib_factor = 4.15385  # Input attenuation scaling
        self.y_zoom = 1.0            # Vertical scale multiplier (0.2x to 5.0x)
        self.y_offset = 0.0          # Vertical offset in Volts
        self.x_span_pts = 400        # Horizontal sample window (X scale)

        # Trigger settings
        self.trigger_level_volts = 1.65 * self.calib_factor
        self.trigger_mode = "Auto"   # Auto, Normal
        self.trigger_edge = "Rising" # Rising, Falling
        self.triggered_flag = False

        # Metrics cache for on-screen HUD
        self.hud_metrics = {
            "vpp": 0.0,
            "vmax": 0.0,
            "vmin": 0.0,
            "vavg": 0.0,
            "freq": 0.0,
            "sps": 0.0,
            "v_div": 0.0,
            "t_div_ms": 0.0
        }

        # Mouse dragging for trigger level
        self.dragging_trigger = False
        self.bind("<Button-1>", self._on_mouse_down)
        self.bind("<B1-Motion>", self._on_mouse_drag)
        self.bind("<ButtonRelease-1>", self._on_mouse_up)
        self.on_trigger_change_cb = None

    def _on_resize(self, event):
        self.width = max(event.width, 200)
        self.height = max(event.height, 150)
        self.draw_screen([], 0, "Standby")

    def _get_v_span(self):
        """Returns total vertical span in volts across the 8 divisions."""
        base_span = 3.3 * self.calib_factor  # ~13.7V base full scale
        return base_span / max(self.y_zoom, 0.05)

    def _volts_to_y(self, volts):
        """Converts scaled input volts to canvas Y pixel coordinate."""
        margin = 32
        eff_height = self.height - (margin * 2)
        v_span = self._get_v_span()
        v_min = self.y_offset
        v_max = self.y_offset + v_span

        fraction = (volts - v_min) / v_span
        y = (self.height - margin) - (fraction * eff_height)
        return max(margin - 10, min(self.height - margin + 10, y))

    def _y_to_volts(self, y):
        """Converts canvas Y pixel coordinate back to input volts."""
        margin = 32
        eff_height = self.height - (margin * 2)
        v_span = self._get_v_span()
        fraction = ((self.height - margin) - y) / eff_height
        return self.y_offset + (fraction * v_span)

    def _on_mouse_down(self, event):
        trig_y = self._volts_to_y(self.trigger_level_volts)
        if abs(event.y - trig_y) <= 15:
            self.dragging_trigger = True

    def _on_mouse_drag(self, event):
        if self.dragging_trigger:
            new_v = self._y_to_volts(event.y)
            self.trigger_level_volts = round(new_v, 2)
            if self.on_trigger_change_cb:
                self.on_trigger_change_cb(self.trigger_level_volts)

    def _on_mouse_up(self, event):
        self.dragging_trigger = False

    def draw_screen(self, samples, sample_rate_sps, mode_str="Live"):
        self.delete("all")
        w = self.width
        h = self.height
        margin_x = 54
        margin_y = 28
        plot_w = w - margin_x - 15
        plot_h = h - (margin_y * 2)

        v_span = self._get_v_span()
        v_div = v_span / 8.0  # Volts per division

        # 1. Background Reticle Grid (10 horizontal x 8 vertical divisions)
        for i in range(11):
            x = margin_x + (i * plot_w / 10.0)
            is_center = (i == 5)
            color = THEME["axis_center"] if is_center else THEME["grid_major"]
            dash = () if is_center else (2, 4)
            self.create_line(x, margin_y, x, h - margin_y, fill=color, dash=dash, width=1)

        for j in range(9):
            y = margin_y + (j * plot_h / 8.0)
            is_center = (j == 4)
            color = THEME["axis_center"] if is_center else THEME["grid_major"]
            dash = () if is_center else (2, 4)
            self.create_line(margin_x, y, w - 15, y, fill=color, dash=dash, width=1)

            # Voltage labels on Y-axis (Properly scaled to input voltage!)
            v_val = (self.y_offset + v_span) - (j * v_div)
            if abs(v_val) < 1.0:
                v_str = f"{v_val*1000.0:0.0f}mV"
            else:
                v_str = f"{v_val:0.2f}V"
            self.create_text(margin_x - 8, y, text=v_str,
                             fill=THEME["text_muted"], font=(FONT_FAMILY, 8), anchor="e")

        # 2. Trigger Level Marker & Line
        trig_y = self._volts_to_y(self.trigger_level_volts)
        self.create_line(margin_x, trig_y, w - 15, trig_y,
                         fill=THEME["trigger_gold"], dash=(4, 4), width=1)
        # Left trigger indicator arrow
        self.create_polygon(margin_x - 12, trig_y - 5, margin_x - 2, trig_y,
                             margin_x - 12, trig_y + 5, fill=THEME["trigger_gold"])
        self.create_text(margin_x - 14, trig_y, text="T", fill=THEME["trigger_gold"],
                         font=(FONT_FAMILY, 7, "bold"), anchor="e")

        # 3. Waveform Plotting with Software Trigger Stabilization
        if len(samples) >= 10:
            # Convert raw 0..4095 into accurately calibrated input volts
            # V_in = (sample / 4095.0) * 3.3 * calib_factor
            volts = [s * (3.3 / 4095.0) * self.calib_factor for s in samples]

            # Calculate waveform metrics in scaled input volts
            v_min = min(volts)
            v_max = max(volts)
            v_pp = v_max - v_min
            v_avg = sum(volts) / len(volts)

            # Trigger search: find index where signal crosses trigger_level_volts
            trig_idx = 0
            found_trigger = False
            display_span = min(len(volts) // 2, self.x_span_pts)
            if display_span < 20:
                display_span = len(volts)

            search_limit = max(1, len(volts) - display_span)
            for k in range(1, search_limit):
                if self.trigger_edge == "Rising":
                    if volts[k - 1] < self.trigger_level_volts <= volts[k]:
                        trig_idx = k
                        found_trigger = True
                        break
                else: # Falling
                    if volts[k - 1] > self.trigger_level_volts >= volts[k]:
                        trig_idx = k
                        found_trigger = True
                        break

            self.triggered_flag = found_trigger

            # Frequency estimation with Schmitt trigger (hysteresis) to eliminate noise jitter
            freq_est = 0.0
            eff_sps = sample_rate_sps if sample_rate_sps > 0 else 50000.0
            if v_pp > (0.10 * self.calib_factor):
                hysteresis = max(0.04 * v_pp, 0.05)
                crossings = []
                state = 0  # -1 = below (v_avg - hyst), +1 = above (v_avg + hyst)
                for k in range(1, len(volts)):
                    v = volts[k]
                    if state != 1 and v > (v_avg + hysteresis):
                        if state == -1:
                            crossings.append(k)
                        state = 1
                    elif state != -1 and v < (v_avg - hysteresis):
                        state = -1

                if len(crossings) >= 2:
                    avg_period_samples = (crossings[-1] - crossings[0]) / (len(crossings) - 1)
                    if avg_period_samples > 0:
                        freq_est = eff_sps / avg_period_samples

            # Time per division calculation
            time_per_div_ms = (display_span / 10.0) / eff_sps * 1000.0

            # Smooth HUD values with Exponential Moving Average (EMA) to eliminate parameter flickering
            alpha = 0.20  # Fast, smooth response (~100 ms time constant)
            if self.hud_metrics["vpp"] == 0.0:
                self.hud_metrics["vpp"] = v_pp
                self.hud_metrics["vmax"] = v_max
                self.hud_metrics["vmin"] = v_min
                self.hud_metrics["vavg"] = v_avg
                self.hud_metrics["freq"] = freq_est
                self.hud_metrics["sps"] = eff_sps
            else:
                self.hud_metrics["vpp"] += alpha * (v_pp - self.hud_metrics["vpp"])
                self.hud_metrics["vmax"] += alpha * (v_max - self.hud_metrics["vmax"])
                self.hud_metrics["vmin"] += alpha * (v_min - self.hud_metrics["vmin"])
                self.hud_metrics["vavg"] += alpha * (v_avg - self.hud_metrics["vavg"])
                if freq_est > 0:
                    if self.hud_metrics["freq"] == 0.0:
                        self.hud_metrics["freq"] = freq_est
                    else:
                        self.hud_metrics["freq"] += alpha * (freq_est - self.hud_metrics["freq"])
                self.hud_metrics["sps"] += alpha * (eff_sps - self.hud_metrics["sps"])

            self.hud_metrics["v_div"] = v_div
            self.hud_metrics["t_div_ms"] = time_per_div_ms

            # Select sample slice starting from trigger
            display_slice = volts[trig_idx: trig_idx + display_span]
            n_pts = len(display_slice)

            if n_pts >= 2:
                points = []
                dx = plot_w / (n_pts - 1)
                for idx, v in enumerate(display_slice):
                    px = margin_x + (idx * dx)
                    py = self._volts_to_y(v)
                    points.extend([px, py])

                # Glow trail
                self.create_line(*points, fill=THEME["trace_glow"], width=4, smooth=False)
                # Primary crisp neon trace
                self.create_line(*points, fill=THEME["trace_cyan"], width=2, smooth=False)
        else:
            # Standby screen message
            self.create_text(margin_x + (plot_w / 2.0), h / 2.0,
                             text="WAITING FOR ADC SAMPLES...\nSelect COM7 and click CONNECT",
                             fill=THEME["text_muted"], font=(FONT_FAMILY, 10, "bold"), justify=tk.CENTER)

        # 4. On-Screen Scaled Measurement Badges (Top-Right HUD)
        hud_x = w - 25
        hud_y = margin_y + 12

        hud_items = [
            (f"Vpp:  {self.hud_metrics['vpp']:0.2f} V", THEME["trace_cyan"]),
            (f"Vavg: {self.hud_metrics['vavg']:0.2f} V", THEME["text_main"]),
            (f"Vmax: {self.hud_metrics['vmax']:0.2f} V", THEME["text_muted"]),
            (f"Vmin: {self.hud_metrics['vmin']:0.2f} V", THEME["text_muted"]),
        ]

        if self.hud_metrics["freq"] > 0:
            if self.hud_metrics["freq"] >= 1000:
                f_str = f"Freq: {self.hud_metrics['freq']/1000.0:0.2f} kHz"
            else:
                f_str = f"Freq: {self.hud_metrics['freq']:0.1f} Hz"
            hud_items.insert(1, (f_str, THEME["trigger_gold"]))

        rate_str = f"{self.hud_metrics['sps']/1000.0:0.1f} kSPS" if self.hud_metrics['sps'] > 0 else "1.9 kSPS"
        hud_items.append((f"Rate: {rate_str}", THEME["text_muted"]))

        # Draw semi-transparent HUD background box
        box_w = 145
        box_h = len(hud_items) * 18 + 10
        self.create_rectangle(hud_x - box_w, hud_y - 5, hud_x, hud_y + box_h,
                              fill="#141820", outline=THEME["card_border"], width=1)

        for i, (text_val, color_val) in enumerate(hud_items):
            self.create_text(hud_x - 10, hud_y + (i * 18) + 6, text=text_val,
                             fill=color_val, font=(FONT_FAMILY, 8, "bold"), anchor="e")

        # Bottom Left: Scale Readouts (Volts/div & Time/div)
        v_div_str = f"{v_div:0.2f} V/div" if v_div >= 1.0 else f"{v_div*1000:0.0f} mV/div"
        t_div_val = self.hud_metrics["t_div_ms"]
        t_div_str = f"{t_div_val:0.1f} ms/div" if t_div_val >= 1.0 else f"{t_div_val*1000:0.0f} us/div"

        scale_hud = f"● {v_div_str} | {t_div_str} | {mode_str}"
        self.create_text(margin_x + 8, h - margin_y - 12,
                         text=scale_hud,
                         fill=THEME["trace_cyan"], font=(FONT_FAMILY, 8, "bold"), anchor="w")


class DSOApp(tk.Tk):
    """Clean & Modern STM32 DSO and Signal Generator GUI Application."""

    def __init__(self):
        super().__init__()

        self.title("STM32 Digital Oscilloscope & DDS Signal Generator")
        self.geometry("1140x740")
        self.minsize(980, 640)
        self.configure(bg=THEME["bg_dark"])

        # State Variables
        self.is_connected = False
        self.is_running = True
        self.current_waveform = "SINE"
        self.current_freq_hz = 1000
        self.current_gain = 0
        self.current_amplitude = 7

        # Initialize Universal Serial Worker
        self.worker = SerialWorker(
            on_connect_cb=self._on_serial_connect,
            on_disconnect_cb=self._on_serial_disconnect,
            on_error_cb=self._on_serial_error,
            on_message_cb=self._on_serial_message
        )

        self._build_styles()
        self._build_ui()
        self._refresh_ports()

        # Keyboard shortcuts
        self.bind("<space>", lambda e: self._toggle_run())
        self.bind("<Control-r>", lambda e: self._refresh_ports())

        # Start 50 FPS Render Loop
        self.after(20, self._render_loop)

    def _build_styles(self):
        style = ttk.Style(self)
        style.theme_use("clam")

        style.configure("TCombobox", fieldbackground=THEME["bg_card"],
                        background=THEME["bg_card"], foreground=THEME["text_main"],
                        arrowcolor=THEME["trace_cyan"], bordercolor=THEME["card_border"])
        style.map("TCombobox", fieldbackground=[("readonly", THEME["bg_card"])],
                  selectbackground=[("readonly", THEME["bg_card"])],
                  selectforeground=[("readonly", THEME["text_main"])])

        # High-Visibility Modern Sliders
        # Cyan Slider (Scope scales, Y-position, DC Offset, Amplitude)
        style.configure("Cyan.Horizontal.TScale",
                        background=THEME["trace_cyan"],
                        troughcolor="#0e1217",
                        bordercolor="#30363d",
                        lightcolor="#58d9ec",
                        darkcolor="#0891b2",
                        sliderthickness=15,
                        sliderlength=24)
        style.map("Cyan.Horizontal.TScale",
                  background=[("active", "#ffffff"), ("focus", "#ffffff"), ("pressed", "#7dd3fc")])

        # Gold Slider (Trigger Level - matching amber/gold trigger line)
        style.configure("Gold.Horizontal.TScale",
                        background=THEME["trigger_gold"],
                        troughcolor="#0e1217",
                        bordercolor="#30363d",
                        lightcolor="#fde047",
                        darkcolor="#ca8a04",
                        sliderthickness=15,
                        sliderlength=24)
        style.map("Gold.Horizontal.TScale",
                  background=[("active", "#ffffff"), ("focus", "#ffffff"), ("pressed", "#fef08a")])

    def _enable_slider_keyboard(self, scale, step, page_step=None):
        """Allows clicking on the slider to focus it, and using Arrow keys / Mouse wheel to adjust."""
        if page_step is None:
            page_step = step * 5

        # Tap/click to focus immediately so arrow keys work
        scale.bind("<Button-1>", lambda e: scale.focus_set(), add="+")

        def on_key(event):
            curr = scale.get()
            low = min(float(scale.cget("from")), float(scale.cget("to")))
            high = max(float(scale.cget("from")), float(scale.cget("to")))
            if event.keysym in ("Right", "Up"):
                scale.set(min(high, curr + step))
                return "break"
            elif event.keysym in ("Left", "Down"):
                scale.set(max(low, curr - step))
                return "break"
            elif event.keysym == "Prior":  # Page Up
                scale.set(min(high, curr + page_step))
                return "break"
            elif event.keysym == "Next":   # Page Down
                scale.set(max(low, curr - page_step))
                return "break"
            elif event.keysym == "Home":
                scale.set(low)
                return "break"
            elif event.keysym == "End":
                scale.set(high)
                return "break"

        def on_wheel(event):
            curr = scale.get()
            low = min(float(scale.cget("from")), float(scale.cget("to")))
            high = max(float(scale.cget("from")), float(scale.cget("to")))
            if event.delta > 0:
                scale.set(min(high, curr + step))
            elif event.delta < 0:
                scale.set(max(low, curr - step))
            return "break"

        scale.bind("<Key>", on_key)
        scale.bind("<MouseWheel>", on_wheel)

    def _build_ui(self):
        # Top Header Bar
        self._build_header_bar()

        # Main Workspace Container
        main_container = tk.Frame(self, bg=THEME["bg_dark"])
        main_container.pack(fill=tk.BOTH, expand=True, padx=12, pady=(0, 6))

        # Left Column: Oscilloscope Viewport & Toolbar
        left_frame = tk.Frame(main_container, bg=THEME["bg_dark"])
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.canvas = OscilloscopeCanvas(left_frame)
        self.canvas.pack(fill=tk.BOTH, expand=True, pady=(0, 6))
        self.canvas.on_trigger_change_cb = self._on_canvas_trigger_drag

        # Oscilloscope Scale & Trigger Toolbar (Under Screen)
        self._build_scope_toolbar(left_frame)

        # Right Column: Control Panels
        right_frame = tk.Frame(main_container, bg=THEME["bg_panel"], width=330,
                               highlightthickness=1, highlightbackground=THEME["card_border"])
        right_frame.pack(side=tk.RIGHT, fill=tk.Y, padx=(10, 0))
        right_frame.pack_propagate(False)

        self._build_control_panels(right_frame)

        # Bottom Status Bar
        self._build_status_bar()

    # --------------------------------------------------------------------------
    # UI Component Builders
    # --------------------------------------------------------------------------

    def _build_header_bar(self):
        header = tk.Frame(self, bg=THEME["bg_panel"], height=52,
                          highlightthickness=1, highlightbackground=THEME["card_border"])
        header.pack(fill=tk.X, padx=12, pady=8)

        # Title & Icon
        title_box = tk.Frame(header, bg=THEME["bg_panel"])
        title_box.pack(side=tk.LEFT, padx=14, pady=8)

        lbl_icon = tk.Label(title_box, text="⚡", font=(FONT_FAMILY, 15),
                            fg=THEME["trace_cyan"], bg=THEME["bg_panel"])
        lbl_icon.pack(side=tk.LEFT, padx=(0, 6))

        lbl_title = tk.Label(title_box, text="STM32 DSO & SIGNAL GENERATOR",
                             font=(FONT_FAMILY, 11, "bold"),
                             fg=THEME["text_main"], bg=THEME["bg_panel"])
        lbl_title.pack(side=tk.LEFT)

        # Connection Controls
        conn_box = tk.Frame(header, bg=THEME["bg_panel"])
        conn_box.pack(side=tk.RIGHT, padx=12, pady=8)

        # Port Dropdown
        tk.Label(conn_box, text="Port:", font=(FONT_FAMILY, 9),
                 fg=THEME["text_muted"], bg=THEME["bg_panel"]).pack(side=tk.LEFT, padx=(6, 4))
        self.cb_ports = ttk.Combobox(conn_box, width=12, state="readonly")
        self.cb_ports.pack(side=tk.LEFT, padx=(0, 4))

        btn_refresh = tk.Button(conn_box, text="⟳", font=(FONT_FAMILY, 10, "bold"),
                                fg=THEME["text_main"], bg=THEME["bg_card"],
                                activebackground=THEME["card_border"], activeforeground=THEME["text_main"],
                                relief=tk.FLAT, bd=0, padx=6, pady=2,
                                command=self._refresh_ports)
        btn_refresh.pack(side=tk.LEFT, padx=(0, 10))

        # Baud Rate Dropdown (Default 2,000,000 baud for maximum speed!)
        tk.Label(conn_box, text="Baud:", font=(FONT_FAMILY, 9),
                 fg=THEME["text_muted"], bg=THEME["bg_panel"]).pack(side=tk.LEFT, padx=(4, 4))
        self.cb_baud = ttk.Combobox(conn_box, width=10, state="readonly",
                                    values=["2000000", "1000000", "921600", "460800", "115200"])
        self.cb_baud.set("2000000")
        self.cb_baud.pack(side=tk.LEFT, padx=(0, 6))

        # 1-Click 2M Turbo Boost Button
        btn_boost = tk.Button(conn_box, text="⚡ 2M Boost", font=(FONT_FAMILY, 8, "bold"),
                              fg=THEME["trace_cyan"], bg=THEME["bg_card"],
                              activebackground=THEME["card_border"], activeforeground=THEME["trace_cyan"],
                              relief=tk.FLAT, bd=0, padx=8, pady=4, cursor="hand2",
                              command=self._boost_to_2m)
        btn_boost.pack(side=tk.LEFT, padx=(0, 8))

        # Connect / Disconnect Button
        self.btn_connect = tk.Button(conn_box, text="CONNECT", font=(FONT_FAMILY, 9, "bold"),
                                     fg="#ffffff", bg=THEME["accent_blue"],
                                     activebackground=THEME["accent_hover"], activeforeground="#ffffff",
                                     relief=tk.FLAT, bd=0, padx=14, pady=4, cursor="hand2",
                                     command=self._toggle_connection)
        self.btn_connect.pack(side=tk.LEFT, padx=(0, 8))

        # Run / Stop Stream Button
        self.btn_run = tk.Button(conn_box, text="RUNNING", font=(FONT_FAMILY, 9, "bold"),
                                 fg="#ffffff", bg=THEME["success_green"],
                                 activebackground="#258337", activeforeground="#ffffff",
                                 relief=tk.FLAT, bd=0, padx=12, pady=4, cursor="hand2",
                                 command=self._toggle_run)
        self.btn_run.pack(side=tk.LEFT)

    def _build_scope_toolbar(self, parent):
        """Dual-row quick toolbar under the oscilloscope viewport for scale and trigger."""
        toolbar = tk.Frame(parent, bg=THEME["bg_panel"],
                           highlightthickness=1, highlightbackground=THEME["card_border"])
        toolbar.pack(fill=tk.X)

        # Row 1: X and Y Axis Scale Sliders
        row_scale = tk.Frame(toolbar, bg=THEME["bg_panel"])
        row_scale.pack(fill=tk.X, padx=10, pady=(6, 2))

        # Y-Axis Scale (Volt Zoom) Slider
        tk.Label(row_scale, text="Y-Scale (V):", font=(FONT_FAMILY, 8, "bold"),
                 fg=THEME["trace_cyan"], bg=THEME["bg_panel"]).pack(side=tk.LEFT, padx=(0, 4))

        self.scale_y_zoom = ttk.Scale(row_scale, from_=0.2, to=5.0, orient=tk.HORIZONTAL,
                                      style="Cyan.Horizontal.TScale", length=120,
                                      command=self._on_y_zoom_change)
        self.scale_y_zoom.set(1.0)
        self.scale_y_zoom.pack(side=tk.LEFT, padx=2)

        self.lbl_y_zoom_val = tk.Label(row_scale, text="1.0x", font=(FONT_FAMILY, 8, "bold"),
                                       fg=THEME["text_main"], bg=THEME["bg_panel"], width=5)
        self.lbl_y_zoom_val.pack(side=tk.LEFT, padx=(0, 10))

        tk.Label(row_scale, text="|", fg=THEME["card_border"], bg=THEME["bg_panel"]).pack(side=tk.LEFT, padx=4)

        # X-Axis Scale (Timebase Zoom) Slider
        tk.Label(row_scale, text="X-Scale (T):", font=(FONT_FAMILY, 8, "bold"),
                 fg=THEME["trace_cyan"], bg=THEME["bg_panel"]).pack(side=tk.LEFT, padx=(6, 4))

        self.scale_x_zoom = ttk.Scale(row_scale, from_=50, to=1500, orient=tk.HORIZONTAL,
                                      style="Cyan.Horizontal.TScale", length=130,
                                      command=self._on_x_zoom_change)
        self.scale_x_zoom.set(400)
        self.scale_x_zoom.pack(side=tk.LEFT, padx=2)

        self.lbl_x_zoom_val = tk.Label(row_scale, text="400 pts", font=(FONT_FAMILY, 8, "bold"),
                                       fg=THEME["text_main"], bg=THEME["bg_panel"], width=7)
        self.lbl_x_zoom_val.pack(side=tk.LEFT, padx=(0, 8))

        # Y-Offset Slider
        tk.Label(row_scale, text="Y-Pos:", font=(FONT_FAMILY, 8),
                 fg=THEME["text_muted"], bg=THEME["bg_panel"]).pack(side=tk.LEFT, padx=(6, 4))

        self.scale_y_pos = ttk.Scale(row_scale, from_=-5.0, to=10.0, orient=tk.HORIZONTAL,
                                     style="Cyan.Horizontal.TScale", length=80,
                                     command=self._on_y_pos_change)
        self.scale_y_pos.set(0.0)
        self.scale_y_pos.pack(side=tk.LEFT, padx=2)

        # Enable click-to-focus and Keyboard Arrow Key / Mouse Wheel navigation
        self._enable_slider_keyboard(self.scale_y_zoom, step=0.1, page_step=0.5)
        self._enable_slider_keyboard(self.scale_x_zoom, step=25, page_step=100)
        self._enable_slider_keyboard(self.scale_y_pos, step=0.2, page_step=1.0)

        # Reset Zoom Button
        btn_reset_scale = tk.Button(row_scale, text="Reset Scale", font=(FONT_FAMILY, 7, "bold"),
                                    fg=THEME["text_muted"], bg=THEME["bg_card"],
                                    activebackground=THEME["card_border"], activeforeground=THEME["text_main"],
                                    relief=tk.FLAT, bd=0, padx=6, pady=2, cursor="hand2",
                                    command=self._reset_scales)
        btn_reset_scale.pack(side=tk.RIGHT, padx=4)

        # Row 2: Trigger Settings
        row_trig = tk.Frame(toolbar, bg=THEME["bg_panel"])
        row_trig.pack(fill=tk.X, padx=10, pady=(2, 6))

        tk.Label(row_trig, text="Trigger:", font=(FONT_FAMILY, 8, "bold"),
                 fg=THEME["text_muted"], bg=THEME["bg_panel"]).pack(side=tk.LEFT, padx=(0, 6))

        self.trig_mode_var = tk.StringVar(value="Auto")
        for mode in ["Auto", "Normal"]:
            rb = tk.Radiobutton(row_trig, text=mode, variable=self.trig_mode_var, value=mode,
                                font=(FONT_FAMILY, 8), fg=THEME["text_main"], bg=THEME["bg_panel"],
                                selectcolor=THEME["bg_card"], activebackground=THEME["bg_panel"],
                                activeforeground=THEME["trace_cyan"],
                                command=self._on_trigger_mode_change)
            rb.pack(side=tk.LEFT, padx=2)

        tk.Label(row_trig, text="|", fg=THEME["card_border"], bg=THEME["bg_panel"]).pack(side=tk.LEFT, padx=6)

        self.trig_edge_var = tk.StringVar(value="Rising")
        for edge, sym in [("Rising", "↗ Rising"), ("Falling", "↘ Falling")]:
            rb = tk.Radiobutton(row_trig, text=sym, variable=self.trig_edge_var, value=edge,
                                font=(FONT_FAMILY, 8), fg=THEME["text_main"], bg=THEME["bg_panel"],
                                selectcolor=THEME["bg_card"], activebackground=THEME["bg_panel"],
                                activeforeground=THEME["trace_cyan"],
                                command=self._on_trigger_edge_change)
            rb.pack(side=tk.LEFT, padx=2)

        tk.Label(row_trig, text="|", fg=THEME["card_border"], bg=THEME["bg_panel"]).pack(side=tk.LEFT, padx=6)

        # Trigger Level Slider
        tk.Label(row_trig, text="Level:", font=(FONT_FAMILY, 8),
                 fg=THEME["text_muted"], bg=THEME["bg_panel"]).pack(side=tk.LEFT, padx=(2, 4))

        self.scale_trig = ttk.Scale(row_trig, from_=0.1, to=12.0, orient=tk.HORIZONTAL,
                                    style="Gold.Horizontal.TScale", length=120,
                                    command=self._on_slider_trigger_change)
        self.scale_trig.set(self.canvas.trigger_level_volts)
        self.scale_trig.pack(side=tk.LEFT, padx=2)
        self._enable_slider_keyboard(self.scale_trig, step=0.1, page_step=0.5)

        self.lbl_trig_val = tk.Label(row_trig, text=f"{self.canvas.trigger_level_volts:0.2f} V",
                                     font=(FONT_FAMILY, 8, "bold"),
                                     fg=THEME["trigger_gold"], bg=THEME["bg_panel"], width=6)
        self.lbl_trig_val.pack(side=tk.LEFT, padx=(2, 8))

        btn_stream = tk.Button(row_trig, text="▶ Resume Stream", font=(FONT_FAMILY, 8, "bold"),
                               fg=THEME["text_main"], bg=THEME["bg_card"],
                               activebackground=THEME["card_border"], activeforeground=THEME["text_main"],
                               relief=tk.FLAT, bd=0, padx=10, pady=2, cursor="hand2",
                               command=lambda: self.worker.send_command("start\r\n"))
        btn_stream.pack(side=tk.RIGHT, padx=4)

    def _build_control_panels(self, parent):
        cards_scroll = tk.Frame(parent, bg=THEME["bg_panel"])
        cards_scroll.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        # ----------------------------------------------------------------------
        # Card 1: Input Calibration & Scaling Info
        # ----------------------------------------------------------------------
        card_calib = self._create_card(cards_scroll, "INPUT SCALE & CALIBRATION")

        calib_row = tk.Frame(card_calib, bg=THEME["bg_card"])
        calib_row.pack(fill=tk.X, padx=8, pady=(4, 6))

        tk.Label(calib_row, text="Scale Factor:", font=(FONT_FAMILY, 8, "bold"),
                 fg=THEME["text_main"], bg=THEME["bg_card"]).pack(side=tk.LEFT, padx=(0, 6))

        self.entry_calib = tk.Entry(calib_row, width=8, font=(FONT_FAMILY, 9, "bold"),
                                    bg=THEME["bg_dark"], fg=THEME["trace_cyan"],
                                    insertbackground=THEME["trace_cyan"], relief=tk.FLAT, bd=3)
        self.entry_calib.insert(0, f"{self.canvas.calib_factor:0.4f}")
        self.entry_calib.pack(side=tk.LEFT, padx=(0, 6))
        self.entry_calib.bind("<Return>", lambda e: self._on_calib_submit())

        btn_apply_calib = tk.Button(calib_row, text="Apply", font=(FONT_FAMILY, 7, "bold"),
                                    fg="#ffffff", bg=THEME["accent_blue"],
                                    activebackground=THEME["accent_hover"], activeforeground="#ffffff",
                                    relief=tk.FLAT, bd=0, padx=8, pady=3, cursor="hand2",
                                    command=self._on_calib_submit)
        btn_apply_calib.pack(side=tk.LEFT)

        lbl_calib_hint = tk.Label(card_calib, text="Calibrated: 1.08 Vpp input = 1.08 Vpp displayed (4.154x)",
                                  font=(FONT_FAMILY, 7), fg=THEME["success_green"], bg=THEME["bg_card"],
                                  anchor="w", justify=tk.LEFT)
        lbl_calib_hint.pack(fill=tk.X, padx=8, pady=(0, 6))

        # ----------------------------------------------------------------------
        # Card 2: Analog Front End (AFE) Range / Gain (U12) & DC Offset (PA5)
        # ----------------------------------------------------------------------
        card_afe = self._create_card(cards_scroll, "DSO INPUT ATTENUATION & DC OFFSET")
        
        # MUX Range Selection
        lbl_gain = tk.Label(card_afe, text="AFE Range / Attenuation Tap (U12 MUX):",
                            font=(FONT_FAMILY, 8), fg=THEME["text_muted"], bg=THEME["bg_card"])
        lbl_gain.pack(anchor="w", padx=8, pady=(4, 2))

        gain_btn_box = tk.Frame(card_afe, bg=THEME["bg_card"])
        gain_btn_box.pack(fill=tk.X, padx=8, pady=(0, 6))

        self.gain_btns = []
        for g in range(4):
            btn = tk.Button(gain_btn_box, text=f"Tap {g}", font=(FONT_FAMILY, 8, "bold"),
                            fg=THEME["text_main"], bg=THEME["bg_panel"],
                            activebackground=THEME["accent_blue"], activeforeground="#ffffff",
                            relief=tk.FLAT, bd=0, padx=8, pady=4, cursor="hand2",
                            command=lambda val=g: self._set_gain(val))
            btn.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
            self.gain_btns.append(btn)
        self._highlight_active_btn(self.gain_btns, self.current_gain)

        # PA5 Hardware DC Offset Slider
        tk.Label(card_afe, text="Hardware DC Offset Bias (PA5 DAC):", font=(FONT_FAMILY, 8, "bold"),
                 fg=THEME["trace_cyan"], bg=THEME["bg_card"]).pack(anchor="w", padx=8, pady=(4, 2))

        offset_slider_box = tk.Frame(card_afe, bg=THEME["bg_card"])
        offset_slider_box.pack(fill=tk.X, padx=8, pady=(0, 2))

        self.scale_hw_offset = ttk.Scale(offset_slider_box, from_=0.0, to=3.3,
                                         orient=tk.HORIZONTAL, style="Cyan.Horizontal.TScale",
                                         command=self._on_hw_offset_change)
        self.scale_hw_offset.set(1.65) # Mid-rail default 1.65V
        self.scale_hw_offset.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 6))
        self._enable_slider_keyboard(self.scale_hw_offset, step=0.05, page_step=0.25)

        self.lbl_hw_offset_val = tk.Label(offset_slider_box, text="1.65 V", font=(FONT_FAMILY, 8, "bold"),
                                          fg=THEME["text_main"], bg=THEME["bg_card"], width=6)
        self.lbl_hw_offset_val.pack(side=tk.RIGHT)

        # Quick Offset Presets
        offset_btn_box = tk.Frame(card_afe, bg=THEME["bg_card"])
        offset_btn_box.pack(fill=tk.X, padx=8, pady=(2, 6))

        for o_label, o_val in [("0.0V (Min)", 0.0), ("1.65V (Center)", 1.65), ("3.3V (Max)", 3.3)]:
            b = tk.Button(offset_btn_box, text=o_label, font=(FONT_FAMILY, 7),
                          fg=THEME["text_muted"], bg=THEME["bg_panel"],
                          relief=tk.FLAT, bd=0, padx=2, pady=2, cursor="hand2",
                          command=lambda val=o_val: self._set_hw_offset(val))
            b.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=1)

        # ----------------------------------------------------------------------
        # Card 3: DDS Signal Generator (AD9833)
        # ----------------------------------------------------------------------
        card_siggen = self._create_card(cards_scroll, "DDS SIGNAL GENERATOR (AD9833)")

        # Waveform Selection Buttons
        tk.Label(card_siggen, text="Waveform Shape:", font=(FONT_FAMILY, 8, "bold"),
                 fg=THEME["text_muted"], bg=THEME["bg_card"]).pack(anchor="w", padx=8, pady=(4, 3))

        wave_box = tk.Frame(card_siggen, bg=THEME["bg_card"])
        wave_box.pack(fill=tk.X, padx=8, pady=(0, 8))

        self.btn_sine = tk.Button(wave_box, text="∿ SINE", font=(FONT_FAMILY, 8, "bold"),
                                  fg=THEME["text_main"], bg=THEME["bg_panel"],
                                  relief=tk.FLAT, bd=0, padx=6, pady=4, cursor="hand2",
                                  command=lambda: self._set_waveform("SINE"))
        self.btn_sine.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=1)

        self.btn_tri = tk.Button(wave_box, text="⋀ TRI", font=(FONT_FAMILY, 8, "bold"),
                                 fg=THEME["text_main"], bg=THEME["bg_panel"],
                                 relief=tk.FLAT, bd=0, padx=6, pady=4, cursor="hand2",
                                 command=lambda: self._set_waveform("TRI"))
        self.btn_tri.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=1)

        self.btn_sq = tk.Button(wave_box, text="⎍ SQUARE", font=(FONT_FAMILY, 8, "bold"),
                                fg=THEME["text_main"], bg=THEME["bg_panel"],
                                relief=tk.FLAT, bd=0, padx=6, pady=4, cursor="hand2",
                                command=lambda: self._set_waveform("SQUARE"))
        self.btn_sq.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=1)
        self._update_wave_buttons()

        # Frequency Numeric Input
        tk.Label(card_siggen, text="Frequency (Hz):", font=(FONT_FAMILY, 8, "bold"),
                 fg=THEME["text_muted"], bg=THEME["bg_card"]).pack(anchor="w", padx=8, pady=(2, 2))

        freq_entry_box = tk.Frame(card_siggen, bg=THEME["bg_card"])
        freq_entry_box.pack(fill=tk.X, padx=8, pady=(0, 6))

        self.entry_freq = tk.Entry(freq_entry_box, font=(FONT_FAMILY, 10, "bold"),
                                   bg=THEME["bg_dark"], fg=THEME["trace_cyan"],
                                   insertbackground=THEME["trace_cyan"], relief=tk.FLAT, bd=4)
        self.entry_freq.insert(0, str(self.current_freq_hz))
        self.entry_freq.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 6))
        self.entry_freq.bind("<Return>", lambda e: self._on_freq_submit())

        btn_set_f = tk.Button(freq_entry_box, text="SET", font=(FONT_FAMILY, 8, "bold"),
                              fg="#ffffff", bg=THEME["accent_blue"],
                              activebackground=THEME["accent_hover"], activeforeground="#ffffff",
                              relief=tk.FLAT, bd=0, padx=10, pady=3, cursor="hand2",
                              command=self._on_freq_submit)
        btn_set_f.pack(side=tk.RIGHT)

        # Quick Frequency Step Buttons
        step_box1 = tk.Frame(card_siggen, bg=THEME["bg_card"])
        step_box1.pack(fill=tk.X, padx=8, pady=(0, 3))
        for step_label, delta in [("-1k", -1000), ("-100", -100), ("+100", 100), ("+1k", 1000)]:
            b = tk.Button(step_box1, text=step_label, font=(FONT_FAMILY, 7, "bold"),
                          fg=THEME["text_main"], bg=THEME["bg_panel"],
                          relief=tk.FLAT, bd=0, padx=2, pady=3, cursor="hand2",
                          command=lambda d=delta: self._adjust_freq_step(d))
            b.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=1)

        step_box2 = tk.Frame(card_siggen, bg=THEME["bg_card"])
        step_box2.pack(fill=tk.X, padx=8, pady=(0, 6))
        for mul_label, factor in [("÷ 10", 0.1), ("× 10", 10.0)]:
            b = tk.Button(step_box2, text=mul_label, font=(FONT_FAMILY, 7, "bold"),
                          fg=THEME["text_main"], bg=THEME["bg_panel"],
                          relief=tk.FLAT, bd=0, padx=2, pady=3, cursor="hand2",
                          command=lambda f=factor: self._adjust_freq_mul(f))
            b.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=1)

        # Common Frequency Presets
        tk.Label(card_siggen, text="Quick Presets:", font=(FONT_FAMILY, 7),
                 fg=THEME["text_muted"], bg=THEME["bg_card"]).pack(anchor="w", padx=8, pady=(2, 2))
        preset_box = tk.Frame(card_siggen, bg=THEME["bg_card"])
        preset_box.pack(fill=tk.X, padx=8, pady=(0, 6))

        for p_label, p_val in [("500Hz", 500), ("1kHz", 1000), ("5kHz", 5000), ("10kHz", 10000)]:
            b = tk.Button(preset_box, text=p_label, font=(FONT_FAMILY, 7),
                          fg=THEME["text_muted"], bg=THEME["bg_panel"],
                          relief=tk.FLAT, bd=0, padx=1, pady=2, cursor="hand2",
                          command=lambda val=p_val: self._set_frequency(val))
            b.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=1)

        # Output Amplitude Tap (U14 MUX)
        amp_header = tk.Frame(card_siggen, bg=THEME["bg_card"])
        amp_header.pack(fill=tk.X, padx=8, pady=(4, 2))
        tk.Label(amp_header, text="Output Amplitude Tap (U14 MUX):", font=(FONT_FAMILY, 8, "bold"),
                 fg=THEME["text_muted"], bg=THEME["bg_card"]).pack(side=tk.LEFT)
        self.lbl_amp_val = tk.Label(amp_header, text=str(self.current_amplitude), font=(FONT_FAMILY, 8, "bold"),
                                    fg=THEME["trace_cyan"], bg=THEME["bg_card"])
        self.lbl_amp_val.pack(side=tk.RIGHT)

        amp_box = tk.Frame(card_siggen, bg=THEME["bg_card"])
        amp_box.pack(fill=tk.X, padx=8, pady=(0, 6))

        self.scale_amp = ttk.Scale(amp_box, from_=0, to=7, orient=tk.HORIZONTAL,
                                   style="Cyan.Horizontal.TScale",
                                   command=self._on_amp_change)
        self.scale_amp.set(self.current_amplitude)
        self.scale_amp.pack(fill=tk.X)
        self._enable_slider_keyboard(self.scale_amp, step=1)

        # ----------------------------------------------------------------------
        # Card 4: 7-Segment Display (MAX7219)
        # ----------------------------------------------------------------------
        card_disp = self._create_card(cards_scroll, "7-SEGMENT DISPLAY (MAX7219)")

        disp_box = tk.Frame(card_disp, bg=THEME["bg_card"])
        disp_box.pack(fill=tk.X, padx=8, pady=(4, 6))

        btn_auto_disp = tk.Button(disp_box, text="Auto Freq Sync", font=(FONT_FAMILY, 8, "bold"),
                                  fg=THEME["text_main"], bg=THEME["bg_panel"],
                                  relief=tk.FLAT, bd=0, padx=8, pady=4, cursor="hand2",
                                  command=lambda: self.worker.send_command("disp freq\r\n"))
        btn_auto_disp.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 4))

        self.entry_disp = tk.Entry(disp_box, width=6, font=(FONT_FAMILY, 9),
                                   bg=THEME["bg_dark"], fg=THEME["text_main"], relief=tk.FLAT, bd=3)
        self.entry_disp.pack(side=tk.LEFT, padx=(0, 4))

        btn_set_disp = tk.Button(disp_box, text="Set Num", font=(FONT_FAMILY, 8),
                                 fg=THEME["text_main"], bg=THEME["bg_panel"],
                                 relief=tk.FLAT, bd=0, padx=6, pady=4, cursor="hand2",
                                 command=self._on_disp_num_submit)
        btn_set_disp.pack(side=tk.LEFT)

    def _create_card(self, parent, title_text):
        card = tk.Frame(parent, bg=THEME["bg_card"], highlightthickness=1,
                        highlightbackground=THEME["card_border"])
        card.pack(fill=tk.X, pady=(0, 8))

        lbl_title = tk.Label(card, text=title_text, font=(FONT_FAMILY, 8, "bold"),
                             fg=THEME["trace_cyan"], bg=THEME["bg_card"])
        lbl_title.pack(anchor="w", padx=8, pady=(5, 3))
        return card

    def _build_status_bar(self):
        status_bar = tk.Frame(self, bg=THEME["bg_panel"], height=26,
                              highlightthickness=1, highlightbackground=THEME["card_border"])
        status_bar.pack(fill=tk.X, side=tk.BOTTOM)

        self.lbl_status = tk.Label(status_bar, text="● DISCONNECTED - Click CONNECT to start",
                                   font=(FONT_FAMILY, 8), fg=THEME["danger_red"], bg=THEME["bg_panel"])
        self.lbl_status.pack(side=tk.LEFT, padx=12, pady=4)

        self.lbl_stream_info = tk.Label(status_bar, text="Dynamic X/Y Scaling | Calibrated 4.154x | PA3 ADC",
                                        font=(FONT_FAMILY, 8), fg=THEME["text_muted"], bg=THEME["bg_panel"])
        self.lbl_stream_info.pack(side=tk.RIGHT, padx=12, pady=4)

    # --------------------------------------------------------------------------
    # Event Handlers & Scale Controls
    # --------------------------------------------------------------------------

    def _on_y_zoom_change(self, val):
        z = float(val)
        self.canvas.y_zoom = z
        if hasattr(self, "lbl_y_zoom_val"):
            self.lbl_y_zoom_val.configure(text=f"{z:0.1f}x")

    def _on_x_zoom_change(self, val):
        pts = int(float(val))
        self.canvas.x_span_pts = pts
        if hasattr(self, "lbl_x_zoom_val"):
            self.lbl_x_zoom_val.configure(text=f"{pts} pts")

    def _on_y_pos_change(self, val):
        self.canvas.y_offset = float(val)

    def _on_hw_offset_change(self, val):
        v = float(val)
        if hasattr(self, "lbl_hw_offset_val"):
            self.lbl_hw_offset_val.configure(text=f"{v:0.2f} V")
        if self.is_connected:
            self.worker.send_command(f"offset {v:0.2f}\r\n")

    def _set_hw_offset(self, volts):
        self.scale_hw_offset.set(volts)
        self._on_hw_offset_change(volts)

    def _reset_scales(self):
        self.scale_y_zoom.set(1.0)
        self.scale_x_zoom.set(400)
        self.scale_y_pos.set(0.0)
        self.canvas.y_zoom = 1.0
        self.canvas.x_span_pts = 400
        self.canvas.y_offset = 0.0
        self.lbl_y_zoom_val.configure(text="1.0x")
        self.lbl_x_zoom_val.configure(text="400 pts")

    def _on_calib_submit(self):
        try:
            val = float(self.entry_calib.get().strip())
            if val > 0:
                self.canvas.calib_factor = val
                self.scale_trig.configure(to=val * 3.3)
                self.canvas.trigger_level_volts = 1.65 * val
                self.scale_trig.set(self.canvas.trigger_level_volts)
                self.lbl_trig_val.configure(text=f"{self.canvas.trigger_level_volts:0.2f} V")
        except ValueError:
            pass

    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.cb_ports["values"] = ports
        if ports:
            default_port = ports[0]
            for p in serial.tools.list_ports.comports():
                if "CH340" in p.description or "USB" in p.description or "STM" in p.description:
                    default_port = p.device
                    break
            self.cb_ports.set(default_port)
        else:
            self.cb_ports.set("")

    def _boost_to_2m(self):
        """Switches connected board or dropdown to 2,000,000 baud with 100kSPS binary streaming."""
        self.cb_baud.set("2000000")
        if self.is_connected and self.worker.ser and self.worker.ser.is_open:
            current_baud = getattr(self.worker.ser, "baudrate", 0)
            if current_baud != 2000000:
                self.lbl_status.configure(text="⚡ Upgrading STM32 UART to 2,000,000 baud...", fg=THEME["trace_cyan"])
                self.update_idletasks()
                # Send commands to STM32 to switch to 50kSPS binary stream & 2M baud
                self.worker.send_command("rate 20\r\n")
                self.worker.send_command("bin\r\n")
                self.worker.send_command("baud 2000000\r\n")
                time.sleep(0.12)
                port = self.cb_ports.get()
                self.worker.disconnect()
                time.sleep(0.12)
                self.worker.connect(port, 2000000)
            else:
                self.worker.send_command("bin\r\n")
                self.worker.send_command("rate 20\r\n")
                self.lbl_status.configure(text="⚡ Turbo Boost Active: 2,000,000 Baud | 50 kSPS Binary", fg=THEME["success_green"])
        else:
            self._toggle_connection()

    def _toggle_connection(self):
        if not self.is_connected:
            port = self.cb_ports.get()
            if not port:
                messagebox.showwarning("Port Required", "Please select a serial port first.")
                return
            try:
                baud = int(self.cb_baud.get())
            except ValueError:
                baud = 115200

            self.btn_connect.configure(text="CONNECTING...", bg=THEME["bg_card"])
            self.update_idletasks()

            success = self.worker.connect(port, baud)
            if not success:
                self.btn_connect.configure(text="CONNECT", bg=THEME["accent_blue"])
        else:
            self.worker.disconnect()

    def _on_serial_connect(self, port, baud):
        self.is_connected = True
        self.btn_connect.configure(text="DISCONNECT", bg=THEME["danger_red"])
        self.lbl_status.configure(text=f"● CONNECTED: {port} @ {baud} bps | Streaming Active",
                                  fg=THEME["success_green"])

    def _on_serial_disconnect(self):
        self.is_connected = False
        self.btn_connect.configure(text="CONNECT", bg=THEME["accent_blue"])
        self.lbl_status.configure(text="● DISCONNECTED", fg=THEME["danger_red"])

    def _on_serial_error(self, err_msg):
        self.lbl_status.configure(text=f"⚠ ERROR: {err_msg}", fg=THEME["danger_red"])

    def _on_serial_message(self, msg_str):
        if len(msg_str) > 0:
            self.lbl_stream_info.configure(text=f"STM32: {msg_str[:50]}")

    def _toggle_run(self):
        self.is_running = not self.is_running
        if self.is_running:
            self.btn_run.configure(text="RUNNING", bg=THEME["success_green"])
            self.worker.send_command("start\r\n")
        else:
            self.btn_run.configure(text="STOPPED", bg=THEME["danger_red"])
            self.worker.send_command("stop\r\n")

    def _on_trigger_mode_change(self):
        self.canvas.trigger_mode = self.trig_mode_var.get()

    def _on_trigger_edge_change(self):
        self.canvas.trigger_edge = self.trig_edge_var.get()

    def _on_slider_trigger_change(self, val):
        v = float(val)
        self.canvas.trigger_level_volts = v
        if hasattr(self, "lbl_trig_val"):
            self.lbl_trig_val.configure(text=f"{v:0.2f} V")

    def _on_canvas_trigger_drag(self, new_volts):
        self.scale_trig.set(new_volts)
        self.lbl_trig_val.configure(text=f"{new_volts:0.2f} V")

    def _set_gain(self, gain_val):
        self.current_gain = gain_val
        self._highlight_active_btn(self.gain_btns, gain_val)
        self.worker.send_command(f"gain {gain_val}\r\n")

    def _highlight_active_btn(self, btn_list, active_idx):
        for idx, b in enumerate(btn_list):
            if idx == active_idx:
                b.configure(bg=THEME["accent_blue"], fg="#ffffff")
            else:
                b.configure(bg=THEME["bg_panel"], fg=THEME["text_main"])

    def _set_waveform(self, wave_type):
        self.current_waveform = wave_type
        self._update_wave_buttons()
        cmd = "sine\r\n" if wave_type == "SINE" else ("tri\r\n" if wave_type == "TRI" else "sq\r\n")
        self.worker.send_command(cmd)

    def _update_wave_buttons(self):
        self.btn_sine.configure(bg=THEME["accent_blue"] if self.current_waveform == "SINE" else THEME["bg_panel"],
                                fg="#ffffff" if self.current_waveform == "SINE" else THEME["text_main"])
        self.btn_tri.configure(bg=THEME["accent_blue"] if self.current_waveform == "TRI" else THEME["bg_panel"],
                               fg="#ffffff" if self.current_waveform == "TRI" else THEME["text_main"])
        self.btn_sq.configure(bg=THEME["accent_blue"] if self.current_waveform == "SQUARE" else THEME["bg_panel"],
                              fg="#ffffff" if self.current_waveform == "SQUARE" else THEME["text_main"])

    def _set_frequency(self, freq_hz):
        if freq_hz < 1: freq_hz = 1
        if freq_hz > 12500000: freq_hz = 12500000
        self.current_freq_hz = int(freq_hz)
        self.entry_freq.delete(0, tk.END)
        self.entry_freq.insert(0, str(self.current_freq_hz))
        self.worker.send_command(f"freq {self.current_freq_hz}\r\n")

    def _on_freq_submit(self):
        txt = self.entry_freq.get().strip().lower()
        try:
            mult = 1.0
            if txt.endswith("khz") or txt.endswith("k"):
                txt = txt.replace("khz", "").replace("k", "").strip()
                mult = 1000.0
            elif txt.endswith("mhz") or txt.endswith("m"):
                txt = txt.replace("mhz", "").replace("m", "").strip()
                mult = 1000000.0
            elif txt.endswith("hz"):
                txt = txt.replace("hz", "").strip()
            val = int(float(txt) * mult)
            self._set_frequency(val)
        except (ValueError, TypeError):
            pass

    def _adjust_freq_step(self, delta):
        self._set_frequency(self.current_freq_hz + delta)

    def _adjust_freq_mul(self, factor):
        self._set_frequency(int(self.current_freq_hz * factor))

    def _on_amp_change(self, val):
        self.current_amplitude = int(float(val))
        if hasattr(self, "lbl_amp_val"):
            self.lbl_amp_val.configure(text=str(self.current_amplitude))
        self.worker.send_command(f"amp {self.current_amplitude}\r\n")

    def _on_disp_num_submit(self):
        val_str = self.entry_disp.get().strip()
        if val_str.isdigit():
            self.worker.send_command(f"disp {val_str}\r\n")

    # --------------------------------------------------------------------------
    # Main Render Loop (Smooth 50-60 FPS)
    # --------------------------------------------------------------------------

    def _render_loop(self):
        if self.is_running:
            # Query enough samples to satisfy x_span_pts
            query_count = max(self.canvas.x_span_pts * 2, 800)
            samples = self.worker.get_samples(query_count)
            mode_desc = f"{self.worker.detected_mode} ({len(samples)} pts)" if self.is_connected else "Offline"
            self.canvas.draw_screen(samples, self.worker.sample_rate_sps, mode_desc)

        # Schedule next frame in 20 ms (~50 FPS)
        self.after(20, self._render_loop)


def main():
    app = DSOApp()
    app.mainloop()

if __name__ == "__main__":
    main()
