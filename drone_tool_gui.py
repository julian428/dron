import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports
import struct
import threading
import time
import sys
import os

# --- KONFIGURACJA ---
BAUD_TELEMETRY = 115200
BAUD_ELRS = 420000
# Nowy format: H(hdr), 9h(imu+mag), 3f(baro), B(tof1), 64h(tof2), 3f(gps), 2B(fix+sats), f(pwr), f(vbat), 3f(att), 2f(alt), 4H(rc), B(crc)
TELEMETRY_FORMAT = "<H9h3fB64h3f2Bff3f2f4HB"
TELEMETRY_SIZE = struct.calcsize(TELEMETRY_FORMAT)

# --- CRSF PROTOCOL HELPERS ---
def crsf_crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80: crc = (crc << 1) ^ 0xD5
            else: crc <<= 1
            crc &= 0xFF
    return crc

def pack_crsf_channels(channels):
    def scale(v): return int((v - 1000) * (1811 - 172) / 1000 + 172)
    bits = 0
    bit_count = 0
    buffer = bytearray()
    for i in range(16):
        val = scale(channels[i]) if i < len(channels) else 992
        bits |= (val << bit_count)
        bit_count += 11
        while bit_count >= 8:
            buffer.append(bits & 0xFF)
            bits >>= 8
            bit_count -= 8
    return buffer

def create_crsf_packet(channels):
    payload = pack_crsf_channels(channels)
    header = bytearray([0xC8, len(payload) + 2, 0x16])
    packet = header + payload
    packet.append(crsf_crc8(packet[2:]))
    return packet

# --- MAIN APPLICATION ---
class DroneGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Dron Rozpoznawczy - Control & Telemetry")
        self.root.geometry("1000x700")
        
        self.tele_port = None
        self.elrs_port = None
        self.running = False
        self.latest_data = None
        self.channels = [1000, 1500, 1500, 1500] + [1000]*12
        self.setup_port_selection()

    def setup_port_selection(self):
        self.start_frame = ttk.Frame(self.root, padding="20")
        self.start_frame.pack(expand=True)
        ttk.Label(self.start_frame, text="KONFIGURACJA PORTÓW", font=('Arial', 14, 'bold')).grid(row=0, columnspan=2, pady=10)
        ports = [p.device for p in serial.tools.list_ports.comports()]
        ttk.Label(self.start_frame, text="Port Telemetrii (USART2):").grid(row=1, column=0, sticky='w')
        self.tele_combo = ttk.Combobox(self.start_frame, values=ports, width=30)
        self.tele_combo.grid(row=1, column=1, pady=5)
        ttk.Label(self.start_frame, text="Port ELRS (USART6):").grid(row=2, column=0, sticky='w')
        self.elrs_combo = ttk.Combobox(self.start_frame, values=ports, width=30)
        self.elrs_combo.grid(row=2, column=1, pady=5)
        ttk.Button(self.start_frame, text="POŁĄCZ", command=self.start_session).grid(row=3, columnspan=2, pady=20)

    def start_session(self):
        tp, ep = self.tele_combo.get(), self.elrs_combo.get()
        if not tp or not ep:
            messagebox.showerror("Błąd", "Wybierz oba porty!")
            return
        try:
            self.tele_port = serial.Serial(tp, BAUD_TELEMETRY, timeout=0.1)
            self.elrs_port = serial.Serial(ep, BAUD_ELRS, timeout=0.1)
            self.tele_port.flushInput()
        except Exception as e:
            messagebox.showerror("Błąd połączenia", str(e))
            return
        self.start_frame.destroy()
        self.setup_main_ui()
        self.running = True
        threading.Thread(target=self.telemetry_worker, daemon=True).start()
        threading.Thread(target=self.elrs_worker, daemon=True).start()
        self.update_ui_loop()

    def setup_main_ui(self):
        self.main_container = ttk.Frame(self.root, padding="10")
        self.main_container.pack(fill='both', expand=True)
        
        left_panel = ttk.LabelFrame(self.main_container, text=" Status drona ", padding="10")
        left_panel.pack(side='left', fill='y', padx=5)
        
        self.lbl_att = ttk.Label(left_panel, text="ATTITUDE: ---", font=('Consolas', 10))
        self.lbl_att.pack(anchor='w', pady=2)
        self.lbl_alt = ttk.Label(left_panel, text="ALTITUDE: ---", font=('Consolas', 10))
        self.lbl_alt.pack(anchor='w', pady=2)
        self.lbl_pwr = ttk.Label(left_panel, text="POWER: ---", font=('Consolas', 10))
        self.lbl_pwr.pack(anchor='w', pady=2)
        self.lbl_gps = ttk.Label(left_panel, text="GPS: ---", font=('Consolas', 10))
        self.lbl_gps.pack(anchor='w', pady=2)
        self.lbl_rc = ttk.Label(left_panel, text="RC CHANS: ---", font=('Consolas', 10), foreground='blue')
        self.lbl_rc.pack(anchor='w', pady=5)
        
        ttk.Separator(left_panel, orient='horizontal').pack(fill='x', pady=10)
        
        ttk.Label(left_panel, text="Throttle:").pack(anchor='w')
        self.sld_thr = ttk.Scale(left_panel, from_=2000, to=1000, orient='vertical', length=200)
        self.sld_thr.pack(pady=5)
        self.sld_thr.set(1000)

        right_panel = ttk.LabelFrame(self.main_container, text=" Macierz ToF 8x8 ", padding="10")
        right_panel.pack(side='right', fill='both', expand=True, padx=5)
        self.canvas_tof = tk.Canvas(right_panel, bg="black", width=420, height=420)
        self.canvas_tof.pack(expand=True)
        self.tof_rects, self.tof_texts = [], []
        cell_size = 50
        for r in range(8):
            row_rects, row_texts = [], []
            for c in range(8):
                x1, y1 = c * cell_size + 10, r * cell_size + 10
                x2, y2 = x1 + cell_size - 2, y1 + cell_size - 2
                rect = self.canvas_tof.create_rectangle(x1, y1, x2, y2, fill="#111", outline="#333")
                txt = self.canvas_tof.create_text((x1+x2)/2, (y1+y2)/2, text="", fill="white", font=('Arial', 7))
                row_rects.append(rect); row_texts.append(txt)
            self.tof_rects.append(row_rects); self.tof_texts.append(row_texts)

    def telemetry_worker(self):
        buffer = bytearray()
        while self.running:
            try:
                chunk = self.tele_port.read(TELEMETRY_SIZE)
                if not chunk: continue
                buffer.extend(chunk)
                while len(buffer) >= TELEMETRY_SIZE:
                    idx = buffer.find(b'\x55\xAA')
                    if idx == -1:
                        buffer = buffer[-(TELEMETRY_SIZE-1):]
                        break
                    if idx > 0:
                        buffer = buffer[idx:]; continue
                    if len(buffer) < TELEMETRY_SIZE: break
                    packet = buffer[:TELEMETRY_SIZE]
                    crc = 0
                    for b in packet[:-1]: crc ^= b
                    if crc == packet[-1]:
                        self.latest_data = struct.unpack(TELEMETRY_FORMAT, packet)
                        buffer = buffer[TELEMETRY_SIZE:]
                    else:
                        buffer = buffer[1:]
            except: break

    def elrs_worker(self):
        while self.running:
            try:
                self.channels[0] = int(self.sld_thr.get())
                self.elrs_port.write(create_crsf_packet(self.channels))
                time.sleep(0.02)
            except: break

    def update_ui_loop(self):
        if self.latest_data:
            d = self.latest_data
            # Mapping based on flat structure:
            # 84:roll, 85:pitch, 86:yaw, 87:fuse_alt, 88:vvel, 83:vbat, 14:current, 13:tof1
            # 89-92: rc_chans[0-3]
            try:
                self.lbl_att.config(text=f"ROLL: {d[84]:>6.1f}°\nPITCH: {d[85]:>5.1f}°\nYAW: {d[86]:>7.1f}°")
                self.lbl_alt.config(text=f"FUSED: {d[87]:>5.2f} m\nVEL: {d[88]:>5.2f} m/s\nToF1: {d[13]} mm")
                self.lbl_pwr.config(text=f"VBAT: {d[83]:.2f} V\nCURR: {d[14]:.2f} A")
                self.lbl_gps.config(text=f"SATS: {d[82]}\nFIX: {d[81]}\nLAT: {d[78]:.5f}\nLON: {d[79]:.5f}")
                self.lbl_rc.config(text=f"RC THR: {d[89]}\nRC ROL: {d[90]}\nRC PIT: {d[91]}\nRC YAW: {d[92]}")
                
                tof_vals = d[14:78]
                for i in range(64):
                    r, c = i // 8, i % 8
                    dist = d[14 + i]
                    color = self.get_color(dist)
                    self.canvas_tof.itemconfig(self.tof_rects[r][c], fill=color)
                    self.canvas_tof.itemconfig(self.tof_texts[r][c], text=str(dist) if dist < 2000 else "")
            except: pass
        self.root.after(50, self.update_ui_loop)

    def get_color(self, d):
        if d <= 0: return "#000"
        v = max(0, min(255, int((d / 2000) * 255)))
        return f'#{255-v:02x}{v:02x}{0:02x}'

if __name__ == "__main__":
    root = tk.Tk(); app = DroneGUI(root); root.mainloop()
