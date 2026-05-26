import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports
import struct
import threading
import time
import os

# --- KONFIGURACJA ---
BAUD_TELEMETRY = 115200
BAUD_ELRS = 420000
# Format: <H(hdr) 9h(raw) 3f(baro) H(tof1) 64h(tof2) 3f(gps) 2B(fix) ff(curr/vbat) 5f(fusion) 16H(rc) 4H(mot) B(sd) B(gpio) B(i2c_cnt) 15B(i2c_list) B(sensor_stat) 2B(IDs) B(crc)
TELEMETRY_FORMAT = "<H9h3fH64h3f2Bff5f16H4HBB B15B B BB B"
TELEMETRY_SIZE = struct.calcsize(TELEMETRY_FORMAT)

# --- CRSF HELPERS ---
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
    bits = 0; bit_count = 0; buffer = bytearray()
    for i in range(16):
        val = scale(channels[i]) if i < len(channels) else 992
        bits |= (val << bit_count); bit_count += 11
        while bit_count >= 8:
            buffer.append(bits & 0xFF); bits >>= 8; bit_count -= 8
    return buffer

def create_crsf_packet(channels):
    payload = pack_crsf_channels(channels)
    header = bytearray([0xC8, len(payload) + 2, 0x16])
    packet = header + payload
    packet.append(crsf_crc8(packet[2:]))
    return packet

# --- UI COMPONENTS ---
class Joystick(tk.Canvas):
    def __init__(self, master, size=180, **kwargs):
        super().__init__(master, width=size, height=size, bg='#1a1a1a', highlightthickness=0, **kwargs)
        self.size, self.center = size, size // 2
        self.radius = size // 2 - 20
        self.pos, self.value = [self.center, self.center], [1500, 1500]
        self.draw()
        self.bind("<B1-Motion>", self.on_move)
        self.bind("<ButtonRelease-1>", self.on_release)

    def draw(self):
        self.delete("all")
        self.create_oval(self.center-self.radius, self.center-self.radius, self.center+self.radius, self.center+self.radius, outline="#007ACC", width=2)
        self.create_line(self.center, 20, self.center, self.size-20, fill="#333")
        self.create_line(20, self.center, self.size-20, self.center, fill="#333")
        self.create_oval(self.pos[0]-18, self.pos[1]-18, self.pos[0]+18, self.pos[1]+18, fill="#007ACC", outline="white", width=2)

    def on_move(self, event):
        dx, dy = event.x - self.center, event.y - self.center
        dist = (dx**2 + dy**2)**0.5
        if dist > self.radius: dx, dy = dx * self.radius / dist, dy * self.radius / dist
        self.pos = [self.center + dx, self.center + dy]
        self.value = [int(1500 + (dx/self.radius)*500), int(1500 - (dy/self.radius)*500)]
        self.draw()

    def on_release(self, event):
        self.pos, self.value = [self.center, self.center], [1500, 1500]; self.draw()

class DroneGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Drone Remote Simulator")
        self.root.geometry("1100x900")
        self.root.configure(bg="#121212")
        self.latest_data, self.channels, self.running = None, [1000, 1500, 1500, 1500] + [1000]*12, False
        self.setup_port_selection()

    def setup_port_selection(self):
        self.start_frame = ttk.Frame(self.root, padding="40"); self.start_frame.pack(expand=True)
        ports = [p.device for p in serial.tools.list_ports.comports()]
        ttk.Label(self.start_frame, text="Config", font=('Arial', 20, 'bold'), foreground="#007ACC").grid(row=0, columnspan=2, pady=30)
        ttk.Label(self.start_frame, text="Telemetry:").grid(row=1, column=0)
        self.tele_combo = ttk.Combobox(self.start_frame, values=ports, width=30); self.tele_combo.grid(row=1, column=1)
        ttk.Label(self.start_frame, text="ELRS Link:").grid(row=2, column=0)
        self.elrs_combo = ttk.Combobox(self.start_frame, values=ports, width=30); self.elrs_combo.grid(row=2, column=1)
        ttk.Button(self.start_frame, text="CONNECT", command=self.start_session).grid(row=3, columnspan=2, pady=40)

    def start_session(self):
        try:
            self.tele_port = serial.Serial(self.tele_combo.get(), BAUD_TELEMETRY, timeout=0.01)
            self.elrs_port = serial.Serial(self.elrs_combo.get(), BAUD_ELRS, timeout=0.01)
        except Exception as e: messagebox.showerror("Error", str(e)); return
        self.start_frame.destroy(); self.setup_main_ui(); self.running = True
        threading.Thread(target=self.telemetry_worker, daemon=True).start()
        threading.Thread(target=self.elrs_worker, daemon=True).start()
        self.update_ui_loop()

    def setup_main_ui(self):
        main = ttk.Frame(self.root, padding="10"); main.pack(fill='both', expand=True)
        left = ttk.Frame(main); left.pack(side='left', fill='y', padx=10)
        
        m_frame = ttk.LabelFrame(left, text=" MOTOR CONTROL ", padding="15")
        m_frame.pack(fill='x', pady=5)
        self.mot_sliders = []
        for i in range(4):
            f = ttk.Frame(m_frame); f.pack(side='left', padx=4)
            s = ttk.Scale(f, from_=2000, to=1000, orient='vertical', length=100)
            s.pack(); s.set(1000); self.mot_sliders.append(s)
            ttk.Label(f, text=f"M{i+1}", font=('Arial', 8)).pack()
        self.sld_master = ttk.Scale(m_frame, from_=2000, to=1000, orient='vertical', length=130)
        self.sld_master.pack(side='left', padx=20); self.sld_master.set(1000)
        ttk.Label(m_frame, text="MASTER", foreground="orange").pack(side='left')

        j_frame = ttk.LabelFrame(left, text=" ATTITUDE JOYSTICK ", padding="15")
        j_frame.pack(fill='x', pady=5); self.joy = Joystick(j_frame); self.joy.pack()

        t_frame = ttk.LabelFrame(left, text=" TOOLS ", padding="10")
        t_frame.pack(fill='x', pady=5)
        self.btn_buzz = tk.Button(t_frame, text=" TRIGGER BUZZER ", bg="#d32f2f", fg="white", relief='flat')
        self.btn_buzz.pack(fill='x', pady=5)
        self.btn_buzz.bind("<Button-1>", lambda e: self.set_aux(1, 2000))
        self.btn_buzz.bind("<ButtonRelease-1>", lambda e: self.set_aux(1, 1000))

        right = ttk.Frame(main); right.pack(side='right', fill='both', expand=True, padx=10)
        tof_f = ttk.LabelFrame(right, text=" TOF 8X8 SPATIAL MAPPING ", padding="10"); tof_f.pack(fill='x')
        self.canvas_tof = tk.Canvas(tof_f, bg="black", width=340, height=340, highlightthickness=0); self.canvas_tof.pack()
        self.tof_rects = [[self.canvas_tof.create_rectangle(c*40+10, r*40+10, c*40+48, r*40+48, fill="#111") for c in range(8)] for r in range(8)]

        self.txt_tele = tk.Text(right, height=40, bg="#000", fg="#00ff00", font=('Consolas', 9), borderwidth=0)
        self.txt_tele.pack(fill='both', expand=True, pady=10)

    def set_aux(self, chan, val): self.channels[4+chan-1] = val

    def telemetry_worker(self):
        buf = bytearray()
        while self.running:
            try:
                c = self.tele_port.read(512)
                if not c: continue
                buf.extend(c)
                while len(buf) >= TELEMETRY_SIZE:
                    idx = buf.find(b'\x55\xAA')
                    if idx == -1: buf = buf[-(TELEMETRY_SIZE-1):]; break
                    if idx > 0: buf = buf[idx:]; continue
                    if len(buf) < TELEMETRY_SIZE: break
                    packet = buf[:TELEMETRY_SIZE]
                    crc = 0
                    for b in packet[:-1]: crc ^= b
                    if crc == packet[-1]:
                        self.latest_data = struct.unpack(TELEMETRY_FORMAT, packet)
                        buf = buf[TELEMETRY_SIZE:]
                    else: buf = buf[1:]
            except: break

    def elrs_worker(self):
        while self.running:
            try:
                self.channels[0], self.channels[1], self.channels[2] = int(self.sld_master.get()), self.joy.value[0], self.joy.value[1]
                for i in range(4): self.channels[5+i] = int(self.mot_sliders[i].get())
                self.elrs_port.write(create_crsf_packet(self.channels)); time.sleep(0.02)
            except: break

    def update_ui_loop(self):
        if self.latest_data:
            d = self.latest_data
            self.txt_tele.delete('1.0', tk.END)
            
            i2c_cnt = d[112]
            i2c_list = d[113:128]
            found_addrs = ", ".join([f"0x{addr:02X}" for addr in i2c_list[:i2c_cnt]])
            
            s_stat = d[128]
            init_report = f"BMP:{'OK' if s_stat&1 else '..'} MPU:{'OK' if s_stat&2 else '..'} QMC:{'OK' if s_stat&4 else '..'} TOF1:{'OK' if s_stat&8 else '..'} TOF2:{'OK' if s_stat&16 else '..'}"
            
            m_id, q_id = d[129], d[130]
            report = f"""[POWER]    VBAT: {d[84]:>5.2f}V | CURR: {d[83]:>5.2f}A
[INIT]     {init_report}
[SENSORS ID] MPU_ID: 0x{m_id:02X} (exp: 0x68) | QMC_ID: 0x{q_id:02X}
[I2C BUS]  FOUND ({i2c_cnt}): {found_addrs}
[RAW ACC]  X:{d[1]:>5} Y:{d[2]:>5} Z:{d[3]:>5}
[RAW GYR]  X:{d[4]:>5} Y:{d[5]:>5} Z:{d[6]:>5}
[RAW MAG]  X:{d[7]:>5} Y:{d[8]:>5} Z:{d[9]:>5}
[ENV]      TEMP: {d[10]:.1f}C | PRESS: {d[11]:.0f}Pa | TOF1: {d[13]}mm
[GPS]      LAT: {d[78]:.6f} | LON: {d[79]:.6f} | SATS: {d[82]} | FIX: {d[81]}
[SYS]      SD: {'OK' if d[110] else 'ERR'} | INTS: TOF1:{'!' if d[111]&1 else '.'} TOF2:{'!' if d[111]&2 else '.'} IMU:{'!' if d[111]&4 else '.'}
[MOTORS]   PWM1:{d[106]} PWM2:{d[107]} PWM3:{d[108]} PWM4:{d[109]}
[RC IN]    THR:{d[90]} ROL:{d[91]} PIT:{d[92]} YAW:{d[93]} AUX1:{d[94]}"""
            self.txt_tele.insert('1.0', report)
            tof = d[14:78]
            for i in range(64):
                r, c = i // 8, i % 8
                v = max(0, min(255, int((tof[i] / 2000) * 255)))
                self.canvas_tof.itemconfig(self.tof_rects[r][c], fill=f'#{255-v:02x}{v:02x}00')
        self.root.after(50, self.update_ui_loop)

if __name__ == "__main__":
    root = tk.Tk(); app = DroneGUI(root); root.mainloop()
