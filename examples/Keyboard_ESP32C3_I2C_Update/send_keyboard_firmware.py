#!/usr/bin/env python3
"""Sends a new firmware image for the T-Deck's keyboard processor (ESP32-C3) through the T-Deck's own USB port, with no programming header.

The T-Deck's main processor must run Keyboard_ESP32C3_I2C_Update.ino, the keyboard must run Keyboard_ESP32C3.ino with the I2C update
(KB_ENABLE_I2C_UPDATE), and a key must have been held down while the keyboard processor powered up (see README.md).

Usage:  python send_keyboard_firmware.py <serial port of the T-Deck> <keyboard firmware.bin>      (needs pyserial)
The .bin is the application image (firmware.bin of the keyboard sketch), not a merged image with a bootloader."""
import hashlib, sys, time
import serial


def check(data):                                       # the check byte of the protocol (see the top of Keyboard_ESP32C3.ino)
    c = 0x5A
    for b in data:
        c = (((c << 1) | (c >> 7)) & 0xFF) ^ b
    return c


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    image = open(sys.argv[2], "rb").read()
    # DTR and RTS are left alone: changing them restarts the ESP32-S3 on its USB port
    s = serial.Serial(sys.argv[1], 115200, timeout=1)
    time.sleep(0.5)
    s.reset_input_buffer()
    s.write(b"^")
    s.flush()
    time.sleep(0.05)
    s.write(("%d %s\n" % (len(image), hashlib.md5(image).hexdigest())).encode())
    s.flush()
    quiet = time.time()
    last = -1
    asked = -1
    again = 0
    while time.time() - quiet < 25:
        line = s.readline().decode("latin1").strip()
        if not line.startswith("KBU"):
            continue
        quiet = time.time()
        if line.startswith("KBU next "):
            n = int(line.split()[2])
            block = image[n * 64:(n + 1) * 64]
            again += n == asked
            asked = n
            data = bytes([n & 255, n >> 8]) + block
            data += bytes([check(data)])
            s.write(data[:32])                          # in two pieces: a USB link has been seen to hold a block back
            s.flush()
            time.sleep(0.001)
            s.write(data[32:])
            s.flush()
            pct = n * 64 * 100 // len(image)
            if pct >= last + 10:
                last = pct
                print("%d%%" % pct, flush=True)
        else:
            print(line, "(%d blocks had to be sent again)" % again)
            sys.exit(0 if line == "KBU done" else 1)
    sys.exit("no answer from the T-Deck")


main()
