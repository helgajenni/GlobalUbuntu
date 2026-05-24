#!/usr/bin/env python3
"""
hw_test.py — Hardware Test Script LSS USV
==========================================
Test thruster dan rudder TANPA ROS — langsung via serial.

Protocol ke MCU: b'its' + motor_pwm(2 byte, little-endian)
                             + rudder_pwm(2 byte, little-endian)

Urutan test yang aman:
  1. Koneksi serial (tanpa DTR reset)
  2. Rudder — tidak berbahaya, motor tidak jalan
  3. Thruster — ramp pelan, konfirmasi manual setiap step
  4. Kombinasi — HANYA di air

Jalankan:
  python3 hw_test.py
  python3 hw_test.py --port /dev/ttyUSB1   (jika port beda)
"""

import serial
import time
import sys
import argparse

# ═══════════════════════════════════════════════════════════════
#  KONFIGURASI — sesuaikan dengan hardware kamu
# ═══════════════════════════════════════════════════════════════
PORT      = '/dev/ttyUSB0'
BAUDRATE  = 115200

# PWM motor/thruster
MOTOR_NEUTRAL = 1500   # stop
MOTOR_T1      = 1550   # ~16% maju — paling pelan
MOTOR_T2      = 1600   # ~24%
MOTOR_T3      = 1650   # ~40%
MOTOR_T4      = 1700   # ~57%  ← batas test aman di darat

# PWM rudder/kemudi
RUDDER_CENTER = 1500   # lurus
RUDDER_LEFT   = 1300   # belok kiri (cek apakah arah benar, balik nilai jika terbalik)
RUDDER_RIGHT  = 1700   # belok kanan

# ═══════════════════════════════════════════════════════════════


# ── Helpers ─────────────────────────────────────────────────────

def send(ser, motor, rudder):
    """Kirim 1 frame perintah ke MCU."""
    motor  = max(1000, min(2000, int(motor)))
    rudder = max(1000, min(2000, int(rudder)))
    data   = b'its'
    data  += motor.to_bytes(2,  byteorder='little', signed=False)
    data  += rudder.to_bytes(2, byteorder='little', signed=False)
    ser.write(data)


def hold(ser, motor, rudder, duration_s, hz=20):
    """Kirim perintah yang sama selama `duration_s` detik pada `hz` Hz."""
    interval = 1.0 / hz
    t0 = time.time()
    while time.time() - t0 < duration_s:
        send(ser, motor, rudder)
        time.sleep(interval)


def stop_all(ser):
    """Stop darurat — kirim neutral 10x."""
    for _ in range(10):
        send(ser, MOTOR_NEUTRAL, RUDDER_CENTER)
        time.sleep(0.05)


def ask(prompt):
    """Input y/n, return True jika y."""
    while True:
        ans = input(f"  {prompt} [y/n]: ").strip().lower()
        if ans in ('y', 'n'):
            return ans == 'y'


def banner(title):
    print("\n" + "═" * 52)
    print(f"  {title}")
    print("═" * 52)


# ── Buka Serial ─────────────────────────────────────────────────

def open_serial(port):
    """
    Buka port dengan DTR=False SEBELUM open().
    Ini mencegah Arduino auto-reset saat koneksi dibuka.
    """
    ser = serial.Serial()
    ser.port     = port
    ser.baudrate = BAUDRATE
    ser.timeout  = 0.5
    ser.dtr      = False   # ← HARUS sebelum open()
    ser.rts      = False
    ser.open()
    return ser


# ═══════════════════════════════════════════════════════════════
#  TEST 0 — Koneksi & Arming
# ═══════════════════════════════════════════════════════════════

def test_koneksi(port):
    banner("TEST 0 — Koneksi Serial & ESC Arming")

    print(f"  Port   : {port}")
    print(f"  Baud   : {BAUDRATE}")
    print(f"  DTR    : False (Arduino tidak akan di-reset)")

    try:
        ser = open_serial(port)
    except serial.SerialException as e:
        print(f"\n  ✗ GAGAL buka port: {e}")
        print()
        print("  Coba:")
        print("    ls /dev/ttyUSB*  atau  ls /dev/ttyACM*")
        print("    sudo chmod 666 /dev/ttyUSB0")
        print("    python3 hw_test.py --port /dev/ttyUSB1")
        return None

    print("  ✓ Port terbuka")
    print("  Menunggu MCU stabil (2 detik)...", end='', flush=True)
    time.sleep(2.0)
    print(" siap")

    print("  Mengirim arming signal (neutral 1500, 1500) × 20...")
    for i in range(20):
        send(ser, MOTOR_NEUTRAL, RUDDER_CENTER)
        time.sleep(0.05)
        if (i + 1) % 5 == 0:
            print(f"    [{i+1}/20] Motor=1500  Rudder=1500"
                  f"  bytes={b'its' + (1500).to_bytes(2,'little') + (1500).to_bytes(2,'little')}")

    print("  ✓ Arming selesai")
    print()
    print("  → Apakah terdengar BEEP dari ESC? (tanda ESC sudah arm)")
    input("    Tekan Enter untuk lanjut...")
    return ser


# ═══════════════════════════════════════════════════════════════
#  TEST 1 — Rudder
# ═══════════════════════════════════════════════════════════════

def test_rudder(ser):
    banner("TEST 1 — Rudder / Kemudi")
    print("  Motor TIDAK akan jalan. Hanya rudder yang digerakkan.")
    print()
    print(f"  RUDDER_LEFT   = {RUDDER_LEFT}  (edit di konfigurasi jika arah terbalik)")
    print(f"  RUDDER_CENTER = {RUDDER_CENTER}")
    print(f"  RUDDER_RIGHT  = {RUDDER_RIGHT}")
    print()

    if not ask("Lanjutkan test rudder?"):
        print("  ⟳ Dilewati.")
        return

    steps = [
        (RUDDER_CENTER, "CENTER  (rudder lurus)",               2.0),
        (RUDDER_LEFT,   "KIRI    (rudder belok kiri)",          3.0),
        (RUDDER_CENTER, "CENTER  (kembali lurus)",              2.0),
        (RUDDER_RIGHT,  "KANAN   (rudder belok kanan)",         3.0),
        (RUDDER_CENTER, "CENTER  (kembali lurus — selesai)",    2.0),
    ]

    print()
    try:
        for pwm, label, dur in steps:
            print(f"  ► Rudder PWM = {pwm}  [{label}]")
            hold(ser, MOTOR_NEUTRAL, pwm, dur)

            if "KIRI" in label or "KANAN" in label:
                ok = ask("    Rudder bergerak ke arah yang benar?")
                if not ok:
                    print("    ⚠  Arah terbalik! Ganti nilai RUDDER_LEFT ↔ RUDDER_RIGHT")
                    print("       di bagian KONFIGURASI atas script ini, lalu jalankan ulang.")

    except KeyboardInterrupt:
        print("\n  ⚠  STOP DARURAT (Ctrl+C)")
    finally:
        stop_all(ser)
        print("  ✓ Rudder kembali CENTER, motor NEUTRAL")


# ═══════════════════════════════════════════════════════════════
#  TEST 2 — Thruster (ramp-up pelan)
# ═══════════════════════════════════════════════════════════════

def test_thruster(ser):
    banner("TEST 2 — Thruster / Motor")
    print("  ⚠  PERHATIAN KESELAMATAN:")
    print("     • Pastikan propeller BEBAS — tidak ada tangan/kabel di dekatnya")
    print("     • Jika di darat: ganjal kapal agar tidak meluncur")
    print("     • Tekan Ctrl+C kapan saja untuk STOP DARURAT")
    print()
    print("  Test akan ramp motor dari NEUTRAL → 1700 (57% forward)")
    print("  Setiap step dikonfirmasi manual sebelum naik.")
    print()

    if not ask("Kondisi aman? Lanjutkan test thruster?"):
        print("  ⟳ Dilewati.")
        return

    ramp = [
        (MOTOR_NEUTRAL, "NEUTRAL — stop",         2.0),
        (MOTOR_T1,      "PWM 1550 — ~16% maju",   3.0),
        (MOTOR_T2,      "PWM 1600 — ~24% maju",   3.0),
        (MOTOR_T3,      "PWM 1650 — ~40% maju",   3.0),
        (MOTOR_T4,      "PWM 1700 — ~57% maju",   3.0),
        (MOTOR_NEUTRAL, "NEUTRAL — stop",         2.0),
    ]

    print()
    try:
        for pwm, label, dur in ramp:
            print(f"  ► Motor PWM = {pwm}  [{label}]")

            # Konfirmasi sebelum naik (kecuali neutral)
            if pwm > MOTOR_NEUTRAL:
                if not ask("    Naik ke step ini?"):
                    print("    ⟳ Test thruster dihentikan di sini.")
                    break

            hold(ser, pwm, RUDDER_CENTER, dur)

            if pwm > MOTOR_NEUTRAL:
                ok = ask("    Thruster berputar / ada respons?")
                if not ok:
                    print("    ✗ Tidak ada respons. Kemungkinan:")
                    print("      • ESC belum arm (cek suara beep)")
                    print("      • PWM range tidak sesuai ESC (cek kalibrasi ESC)")
                    print("      • Wiring bermasalah")
                    break

    except KeyboardInterrupt:
        print("\n  ⚠  STOP DARURAT (Ctrl+C)")
    finally:
        stop_all(ser)
        print("  ✓ Motor NEUTRAL (stop)")


# ═══════════════════════════════════════════════════════════════
#  TEST 3 — Kombinasi (HANYA di air)
# ═══════════════════════════════════════════════════════════════

def test_kombinasi(ser):
    banner("TEST 3 — Kombinasi Motor + Rudder  [HANYA DI AIR]")
    print("  Test ini menjalankan motor + rudder bersamaan.")
    print("  Throttle rendah (1600 ≈ 24%) untuk keamanan.")
    print()
    print("  ⚠  JANGAN lakukan ini di darat — kapal akan meluncur!")
    print()

    if not ask("Kapal sudah di air? Lanjutkan test kombinasi?"):
        print("  ⟳ Dilewati.")
        return

    MOTOR_RENDAH = 1600

    sequences = [
        (MOTOR_RENDAH, RUDDER_CENTER, 3.0, "MAJU LURUS"),
        (MOTOR_RENDAH, RUDDER_LEFT,   3.0, "MAJU + BELOK KIRI"),
        (MOTOR_RENDAH, RUDDER_CENTER, 2.0, "LURUS sebentar"),
        (MOTOR_RENDAH, RUDDER_RIGHT,  3.0, "MAJU + BELOK KANAN"),
        (MOTOR_NEUTRAL, RUDDER_CENTER, 2.0, "STOP"),
    ]

    print()
    try:
        for motor, rudder, dur, label in sequences:
            print(f"  ► [{label}]  Motor={motor}  Rudder={rudder}  ({dur:.0f}s)")
            hold(ser, motor, rudder, dur)

    except KeyboardInterrupt:
        print("\n  ⚠  STOP DARURAT (Ctrl+C)")
    finally:
        stop_all(ser)
        print("  ✓ Motor STOP, Rudder CENTER")


# ═══════════════════════════════════════════════════════════════
#  MAIN
# ═══════════════════════════════════════════════════════════════

def main():
    parser = argparse.ArgumentParser(description="LSS USV Hardware Test")
    parser.add_argument('--port', default=PORT,
                        help=f'Serial port (default: {PORT})')
    parser.add_argument('--test', choices=['rudder', 'thruster', 'kombinasi', 'all'],
                        default='all',
                        help='Pilih test yang dijalankan (default: all)')
    args = parser.parse_args()

    print()
    print("╔══════════════════════════════════════════════════╗")
    print("║   LSS USV — Hardware Test                       ║")
    print("║   Ctrl+C kapan saja = STOP DARURAT              ║")
    print("╚══════════════════════════════════════════════════╝")

    # TEST 0: wajib selalu
    ser = test_koneksi(args.port)
    if ser is None:
        sys.exit(1)

    try:
        if args.test in ('rudder', 'all'):
            test_rudder(ser)

        if args.test in ('thruster', 'all'):
            test_thruster(ser)

        if args.test in ('kombinasi', 'all'):
            test_kombinasi(ser)

    except KeyboardInterrupt:
        print("\n\n  ⚠  STOP DARURAT (Ctrl+C dari main)")
    finally:
        if ser and ser.is_open:
            stop_all(ser)
            ser.close()
            print("\n  Serial port ditutup. Selesai.")


if __name__ == '__main__':
    main()
