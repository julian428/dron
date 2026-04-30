import serial
import serial.tools.list_ports
import struct
import time
import threading
import os
import sys

# --- KONFIGURACJA PRĘDKOŚCI ---
BAUD_TELEMETRY = 115200
BAUD_ELRS = 420000

# --- PROTOKÓŁ TELEMETRII (Zgodny z main.c: TelemetryPacket) ---
TELEMETRY_FORMAT = "<H6h3h3fB64h2df2Bf3f2fB"
TELEMETRY_SIZE = struct.calcsize(TELEMETRY_FORMAT)

# --- SYMULACJA ELRS (Protokół CRSF) ---
def crsf_crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = (crc << 1) ^ 0xD5
            else:
                crc <<= 1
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

def select_port(prompt_msg):
    ports = sorted(serial.tools.list_ports.comports())
    if not ports:
        print("Nie znaleziono żadnych portów szeregowych!")
        sys.exit(1)
    
    print(f"\n--- {prompt_msg} ---")
    for i, port in enumerate(ports):
        print(f"{i}: {port.device} - {port.description}")
    
    while True:
        try:
            idx = int(input(f"Wybierz numer portu (0-{len(ports)-1}): "))
            if 0 <= idx < len(ports):
                return ports[idx].device
        except ValueError:
            pass
        print("Nieprawidłowy wybór, spróbuj ponownie.")

# --- LOGIKA APLIKACJI ---
class DroneApp:
    def __init__(self, port_tele, port_elrs):
        self.port_tele = port_tele
        self.port_elrs = port_elrs
        self.tele_data = None
        self.channels = [1000, 1500, 1500, 1500] + [1000]*12
        self.running = True

    def elrs_sender(self):
        try:
            with serial.Serial(self.port_elrs, BAUD_ELRS) as ser:
                while self.running:
                    packet = create_crsf_packet(self.channels)
                    ser.write(packet)
                    time.sleep(0.02)
        except Exception as e:
            print(f"\n[ELRS] Błąd portu {self.port_elrs}: {e}")

    def telemetry_receiver(self):
        try:
            with serial.Serial(self.port_tele, BAUD_TELEMETRY, timeout=0.1) as ser:
                while self.running:
                    header = ser.read(1)
                    if header == b'\x55':
                        header2 = ser.read(1)
                        if header2 == b'\xAA':
                            payload = ser.read(TELEMETRY_SIZE - 2)
                            if len(payload) == TELEMETRY_SIZE - 2:
                                full = b'\x55\xAA' + payload
                                crc = 0
                                for b in full[:-1]: crc ^= b
                                if crc == full[-1]:
                                    self.tele_data = struct.unpack(TELEMETRY_FORMAT, full)
        except Exception as e:
            print(f"\n[TELE] Błąd portu {self.port_tele}: {e}")

    def display_ui(self):
        while self.running:
            if self.tele_data:
                d = self.tele_data
                os.system('clear' if os.name == 'posix' else 'cls')
                print("==========================================================")
                print("   SYMULATOR ELRS (USART6) & MONITOR TELEMETRII (USART2)  ")
                print(f"   PORT ELRS: {self.port_elrs} | PORT TELE: {self.port_tele}")
                print("==========================================================")
                print(f" STATUS FUZJI | Roll: {d[84]:>6.1f} | Pitch: {d[85]:>6.1f} | Yaw: {d[86]:>6.1f}")
                print(f" WYSOKOŚĆ      | Fused: {d[87]:>5.2f}m | V.Vel: {d[88]:>5.2f}m/s | ToF1: {d[13]}mm")
                print(f" ZASILANIE     | Prąd: {d[83]:>5.2f}A")
                print(f" GPS           | Sats: {d[82]:>2} | Fix: {d[81]} | Lat: {d[78]:.6f} | Lon: {d[79]:.6f}")
                print(f" BARO/IMU      | Press: {d[11]:.0f}Pa | Temp: {d[10]:.1f}C | AccZ: {d[3]}")
                
                print("\nMACIERZ TOF2 (VL53L5CX 8x8) [mm]:")
                tof_matrix = d[14:78]
                for i in range(8):
                    row = tof_matrix[i*8:(i+1)*8]
                    print(" ".join(f"{val:>4}" for val in row))
                
                print("\n----------------------------------------------------------")
                print(" Wciśnij Ctrl+C aby wyjść")
            else:
                sys.stdout.write(f"\rOczekiwanie na dane z drona na {self.port_tele}...")
                sys.stdout.flush()
            time.sleep(0.05)

if __name__ == "__main__":
    print("Inicjalizacja aplikacji drona...")
    p_tele = select_port("Wybierz port TELEMETRII (USART2 / STM32 TX)")
    p_elrs = select_port("Wybierz port ELRS (USART6 / STM32 RX)")
    
    app = DroneApp(p_tele, p_elrs)
    t1 = threading.Thread(target=app.elrs_sender, daemon=True)
    t2 = threading.Thread(target=app.telemetry_receiver, daemon=True)
    t1.start()
    t2.start()
    
    try:
        app.display_ui()
    except KeyboardInterrupt:
        app.running = False
        print("\nZamykanie...")
