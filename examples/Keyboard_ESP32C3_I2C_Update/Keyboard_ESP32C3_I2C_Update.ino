/**
 * @file      Keyboard_ESP32C3_I2C_Update.ino
 * @license   MIT
 * @date      2026-12-07
 *
 * Runs on the T-Deck's MAIN processor (ESP32-S3). Sends a new firmware image to the KEYBOARD processor (ESP32-C3) over I2C, so the
 * keyboard's 6-pin programming header does not have to be wired. The image comes from a computer over USB: send_keyboard_firmware.py in
 * this folder. Needs the keyboard to run Keyboard_ESP32C3.ino with the optional I2C update (KB_ENABLE_I2C_UPDATE), and **a key held
 * down while the keyboard processor powers up** (see README.md): otherwise the keyboard refuses the update.
 *
 * Serial protocol with the computer (115200 baud):
 *   computer: '^'  then  "<image size> <md5 of the image, 32 lower-case hex characters>\n"
 *   this sketch:  "KBU next <n>\n"   for block n (64 bytes each), answered with: n (2 bytes, low first), the block, a check byte
 *   finally:  "KBU done"  or  "KBU fail: <why>"
 */
#include <Arduino.h>
#include <Wire.h>

#define BOARD_POWERON       10
#define BOARD_I2C_SDA       18
#define BOARD_I2C_SCL       8
#define KB_ADDRESS          0x55

#define KB_UPDATE_BEGIN_CMD 0x20
#define KB_UPDATE_DATA_CMD  0x21
#define KB_UPDATE_END_CMD   0x22
#define KB_UPDATE_ABORT_CMD 0x23
#define KB_BLOCK            64
#define KB_BEGIN_LEN        (1 + 4 + 4 + 32)
#define KB_FRAME_MOST       (4 + KB_BLOCK + 1)
enum { KB_UP_READY = 0, KB_UP_BUSY = 1, KB_UP_FAILED = 2, KB_UP_DONE = 3, KB_UP_LOCKED = 4 };

static uint8_t kbCheck(const uint8_t *p, size_t n)
{
    uint8_t c = 0x5A;
    for (size_t i = 0; i < n; i++) {
        c = (uint8_t)(((c << 1) | (c >> 7)) ^ p[i]);
    }
    return c;
}

// Offers a frame until the keyboard takes it, for up to 3 s (the keyboard may be busy for a moment)
static bool kbSend(const uint8_t *f, size_t n)
{
    uint32_t t0 = millis();
    do {
        Wire.beginTransmission(KB_ADDRESS);
        Wire.write(f, n);
        if (Wire.endTransmission() == 0) {
            return true;
        }
        delay(3);
    } while (millis() - t0 < 3000);
    return false;
}

static bool kbStatus(uint8_t &state, uint16_t &next)
{
    if (Wire.requestFrom((uint8_t)KB_ADDRESS, (uint8_t)4) != 4) {
        return false;
    }
    uint8_t s[4];
    for (auto &b : s) {
        b = Wire.read();
    }
    if (s[0] != 'U') {
        return false;                       // an ordinary key byte: no update is running
    }
    state = s[1];
    next = (uint16_t)(s[2] | s[3] << 8);
    return true;
}

// Waits until the keyboard is no longer busy; true if it is ready and wants block `wantNext`
static bool kbWaitFor(uint16_t wantNext, uint8_t &state, uint16_t &next, uint32_t most)
{
    uint32_t t0 = millis();
    while (millis() - t0 < most) {
        delay(2);
        if (kbStatus(state, next) && state != KB_UP_BUSY) {
            return state != KB_UP_FAILED && state != KB_UP_LOCKED && next == wantNext;
        }
    }
    return false;
}

// Throws away whatever is still arriving from the computer, until 300 ms of quiet
static void drain()
{
    uint32_t t0 = millis();
    while (millis() - t0 < 300) {
        if (Serial.available()) {
            Serial.read();
            t0 = millis();
        } else {
            delay(1);
        }
    }
}

static void abortUpdate()
{
    const uint8_t stop = KB_UPDATE_ABORT_CMD;
    kbSend(&stop, 1);
    drain();
}

static void update()
{
    Serial.setTimeout(5000);
    char line[64];
    size_t at = Serial.readBytesUntil('\n', line, sizeof line - 1);
    line[at] = 0;
    unsigned long size = 0;
    char md5[40] = "";
    if (sscanf(line, "%lu %32s", &size, md5) != 2 || strlen(md5) != 32 || size < 10000 || size > 0x140000) {
        Serial.println("KBU fail: bad request");
        return;
    }
    uint8_t f[KB_FRAME_MOST], state = 0;
    uint16_t next = 0;

    f[0] = KB_UPDATE_BEGIN_CMD;
    f[1] = 'K'; f[2] = 'B'; f[3] = 'U'; f[4] = 'P';
    for (int i = 0; i < 4; i++) {
        f[5 + i] = (uint8_t)(size >> (8 * i));
    }
    memcpy(f + 9, md5, 32);
    if (!kbSend(f, KB_BEGIN_LEN) || !kbWaitFor(0, state, next, 15000)) {
        Serial.println(state == KB_UP_LOCKED ? "KBU fail: locked: hold a key while the keyboard powers up (see README.md)"
                                             : "KBU fail: the keyboard did not start the update (does it run the updatable firmware?)");
        drain();
        return;
    }

    uint8_t d[KB_BLOCK];
    uint32_t sent = 0;
    uint16_t block = 0;
    while (sent < size) {
        int n = size - sent > KB_BLOCK ? KB_BLOCK : (int)(size - sent);
        bool have = false;
        for (int k = 0; k < 8 && !have; k++) {                  // a block that does not arrive whole is cleared away and asked for again
            Serial.printf("KBU next %u\n", block);
            uint8_t in[KB_BLOCK + 3];
            Serial.setTimeout(600);
            have = Serial.readBytes(in, n + 3) == (size_t)(n + 3) && kbCheck(in, n + 2) == in[n + 2] && (uint16_t)(in[0] | in[1] << 8) == block;
            if (have) {
                memcpy(d, in + 2, n);
            } else {
                drain();
            }
        }
        if (!have) {
            Serial.println("KBU fail: the computer stopped sending");
            abortUpdate();
            return;
        }
        f[0] = KB_UPDATE_DATA_CMD;
        f[1] = (uint8_t)block;
        f[2] = (uint8_t)(block >> 8);
        f[3] = (uint8_t)n;
        memcpy(f + 4, d, n);
        f[4 + n] = kbCheck(f + 1, 3 + n);
        bool ok = false;
        for (int k = 0; k < 6 && !ok; k++) {
            ok = kbSend(f, 4 + n + 1) && kbWaitFor((uint16_t)(block + 1), state, next, 3000);
            if (state == KB_UP_FAILED) {
                break;
            }
        }
        if (!ok) {
            Serial.printf("KBU fail: block %u was not taken\n", block);
            abortUpdate();
            return;
        }
        sent += n;
        block++;
    }

    const uint8_t end = KB_UPDATE_END_CMD;
    if (!kbSend(&end, 1)) {
        Serial.println("KBU fail: the end was not taken");
        return;
    }
    uint32_t t0 = millis();
    while (millis() - t0 < 10000) {
        delay(20);
        if (kbStatus(state, next)) {
            if (state == KB_UP_DONE) {
                Serial.println("KBU done");
                return;
            }
            if (state == KB_UP_FAILED) {
                Serial.println("KBU fail: the keyboard refused the image (wrong MD5 or size)");
                return;
            }
        }
    }
    Serial.println("KBU fail: no final answer");
}

void setup()
{
    Serial.begin(115200);
    pinMode(BOARD_POWERON, OUTPUT);
    digitalWrite(BOARD_POWERON, HIGH);          // powers the keyboard processor: hold a key now if you want to update it
    delay(500);                                 // the keyboard processor needs this long before it answers
    Wire.begin(BOARD_I2C_SDA, BOARD_I2C_SCL);
    Serial.println("Keyboard I2C update: ready. Send '^' from send_keyboard_firmware.py");
}

void loop()
{
    if (Serial.available() && Serial.read() == '^') {
        update();
    }
    delay(1);
}
