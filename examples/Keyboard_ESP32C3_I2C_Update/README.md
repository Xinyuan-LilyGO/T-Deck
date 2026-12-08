# Updating the keyboard firmware over I2C

The T-Deck's keyboard is an ESP32-C3 with its own firmware (`../Keyboard_ESP32C3`). Changing it normally means wiring a 6-pin programming
header each time. With the optional I2C update in `Keyboard_ESP32C3.ino` (`KB_ENABLE_I2C_UPDATE`, on by default), the T-Deck's main processor can
send a new image to it over the I2C bus, through the T-Deck's own USB port.

**It is locked unless a key is held down while the keyboard processor powers up**, so nothing can reprogram the keyboard by accident or
from a program that happens to write to I2C address 0x55. A bad or interrupted transfer leaves the running keyboard firmware untouched: the new
image is checked against its MD5 before it is used.

## What you need

* The keyboard already running `Keyboard_ESP32C3.ino` with this update in it. **The first installation still needs the programming header**
  (or the factory image does not have it): after that, updates are over I2C.
* The keyboard flash must have two application slots (the default 4 MB partition table has them).
* This folder's sketch on the T-Deck's main processor, and `pyserial` on your computer.

## Steps

1. Build the keyboard sketch for the ESP32-C3 (DIO flash mode) and take its application image, `firmware.bin` (not a merged image with the bootloader).
2. Flash `Keyboard_ESP32C3_I2C_Update.ino` to the T-Deck (the ESP32-S3).
3. **Hold down any key and press the T-Deck's reset button; keep the key down until the serial monitor says "Keyboard I2C update: ready"**.
   (The keyboard processor looks at the keys for half a second after it powers up. A key held then opens a two minute window in which
   an update may begin.) Close the serial monitor.
4. Within two minutes, run: `python send_keyboard_firmware.py <serial port of the T-Deck> firmware.bin`
5. It prints the progress and, at the end, `KBU done`; the keyboard restarts into the new firmware by itself.

If it says `locked`, the key was not held at power-on, or the two minutes have passed: do step 3 again.

## The protocol

It is described at the top of `../Keyboard_ESP32C3/Keyboard_ESP32C3.ino`: four commands (`0x20` begin, `0x21` one 64-byte block with a check byte,
`0x22` end, `0x23` abort) and a 4-byte status read (`'U'`, state, next block wanted). The sender sketch here is a small implementation of it, with a
retry for a block that arrives damaged.

## Tested

The keyboard side and the sender are ports of code that has updated one T-Deck Plus's keyboard several times (https://github.com/radiohound/lora-aprs-pager,
`src/tdeck_keyboard` and `src/boards/tdeck/app/kbtalk.h`). The locked-unless-a-key-is-held part is new in this version. See the pull request for what
was run on hardware and what was only compiled.
