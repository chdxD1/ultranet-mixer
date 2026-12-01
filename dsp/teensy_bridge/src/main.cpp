// Teensy 4.x: USB-serial to I2C bridge for the ADAU1466 (replaces the USBi).
//
// Wiring: pin 19 SCL -> board SCLs (USBi header pin 1), pin 18 SDA -> SDAs
// (pin 3), GND -> GND (pin 10). 3.3 V logic. Optional VIN -> 5V0 (pin 4).
//
// Binary protocol on the USB serial port (all multi-byte fields big endian):
//   host 'P'                                   -> 'p' 0x01            ping / version
//   host 'W' chip addr16 len16 data[len]       -> 'w' status          block write
//   host 'R' chip addr16 len16                 -> 'r' status data[len] block read
//   host 'S'                                   -> 's' n addr[n]       I2C scan
//   host 'M' mode                              -> 'm' mode            0 = I2C (default), 1 = SPI (sends the 3 SS pulses)
//   host 'V'                                   -> 'v' sda_mV16 scl_mV16  idle bus voltage (pins as plain inputs)
//   host 'C'                                   -> 'c'                 bus clear: 9 SCL pulses + STOP, then Wire restart
// chip = 7-bit I2C address. status 0 = ok, else the Wire error code of the
// first failing transfer (2 = address NACK, 3 = data NACK, 4 = other).
//
// The ADAU146x control port auto-increments its subaddress once per data
// word (4 bytes in memory, 2 bytes in the register space at 0xF000+), so a
// long block is split into word-aligned chunks that each restate the address.

#include <Arduino.h>
#include <Wire.h>

// SPI alternative (ADAU146x slave port, SPI mode 3), bit-banged (~1 MHz) on the
// hardware SPI pins (10 = chip select):
//   Teensy 11 MOSI -> MOSIs (header pin 8), 12 MISO -> MISOs (pin 5),
//   13 SCK -> SCKs (pin 7), 10 CS -> SSs (pin 9).
// Pin 13 is also the LED, so no activity LED in this firmware.
static const int SPI_SCK = 13, SPI_MOSI = 11, SPI_MISO = 12, SPI_CS = 10;
static bool spi_mode = false;

static const uint32_t I2C_HZ = 400000;
static const size_t MAX_BLOCK = 4096;         // per host command
static const size_t CHUNK = 132;              // data bytes per I2C transaction (Teensy 4 Wire buffer is 136; 2 addr + 132)

static uint8_t buf[MAX_BLOCK];

static inline uint8_t word_size(uint16_t addr) { return addr >= 0xF000 ? 2 : 4; }

static bool read_exact(uint8_t *dst, size_t n) {
    size_t got = 0;
    uint32_t t0 = millis();
    while (got < n) {
        int c = Serial.read();
        if (c >= 0) { dst[got++] = (uint8_t)c; t0 = millis(); }
        else if (millis() - t0 > 2000) return false;
    }
    return true;
}

static void spi_select(bool on) {
    digitalWriteFast(SPI_CS, on ? LOW : HIGH);
    delayNanoseconds(200);
}

// SPI mode 3: SCK idles high, MOSI changes on the falling edge, both sides sample on the rising edge
static uint8_t spi_xfer(uint8_t out) {
    uint8_t in = 0;
    for (int i = 7; i >= 0; i--) {
        digitalWriteFast(SPI_SCK, LOW);
        digitalWriteFast(SPI_MOSI, (out >> i) & 1);
        delayNanoseconds(400);
        digitalWriteFast(SPI_SCK, HIGH);
        delayNanoseconds(150);
        in = (in << 1) | digitalReadFast(SPI_MISO);
        delayNanoseconds(250);
    }
    return in;
}

static void spi_begin() {
    pinMode(SPI_CS, OUTPUT);   digitalWriteFast(SPI_CS, HIGH);
    pinMode(SPI_SCK, OUTPUT);  digitalWriteFast(SPI_SCK, HIGH);
    pinMode(SPI_MOSI, OUTPUT); digitalWriteFast(SPI_MOSI, LOW);
    pinMode(SPI_MISO, INPUT);
}

static void spi_end() {
    pinMode(SPI_CS, INPUT); pinMode(SPI_SCK, INPUT); pinMode(SPI_MOSI, INPUT);
}

static uint8_t spi_write(uint16_t addr, const uint8_t *data, size_t len) {
    spi_select(true);
    spi_xfer(0x00);                            // chip address 0, write
    spi_xfer((uint8_t)(addr >> 8)); spi_xfer((uint8_t)addr);
    for (size_t i = 0; i < len; i++) spi_xfer(data[i]);
    spi_select(false);
    return 0;
}

static uint8_t spi_read(uint16_t addr, uint8_t *data, size_t len) {
    spi_select(true);
    spi_xfer(0x01);                            // chip address 0, read
    spi_xfer((uint8_t)(addr >> 8)); spi_xfer((uint8_t)addr);
    for (size_t i = 0; i < len; i++) data[i] = spi_xfer(0x00);
    spi_select(false);
    return 0;
}

static uint8_t i2c_write(uint8_t chip, uint16_t addr, const uint8_t *data, size_t len) {
    if (spi_mode) return spi_write(addr, data, len);
    size_t pos = 0;
    uint8_t ws = word_size(addr);
    size_t step = (CHUNK / ws) * ws;
    while (pos < len) {
        size_t n = min(step, len - pos);
        Wire.beginTransmission(chip);
        Wire.write((uint8_t)(addr >> 8));
        Wire.write((uint8_t)addr);
        Wire.write(data + pos, n);
        uint8_t st = Wire.endTransmission(true);
        if (st) return st;
        pos += n;
        addr += (n + ws - 1) / ws;
    }
    return 0;
}

static uint8_t i2c_read(uint8_t chip, uint16_t addr, uint8_t *data, size_t len) {
    if (spi_mode) return spi_read(addr, data, len);
    size_t pos = 0;
    uint8_t ws = word_size(addr);
    size_t step = (CHUNK / ws) * ws;
    while (pos < len) {
        size_t n = min(step, len - pos);
        Wire.beginTransmission(chip);
        Wire.write((uint8_t)(addr >> 8));
        Wire.write((uint8_t)addr);
        uint8_t st = Wire.endTransmission(false);      // repeated start
        if (st) return st;
        size_t got = Wire.requestFrom(chip, (uint8_t)n, (uint8_t)true);
        if (got != n) return 4;
        for (size_t i = 0; i < n; i++) data[pos + i] = Wire.read();
        pos += n;
        addr += (n + ws - 1) / ws;
    }
    return 0;
}

void setup() {
    Serial.begin(115200);                      // USB CDC, the rate is ignored
    Wire.begin();
    Wire.setClock(I2C_HZ);
}

void loop() {
    int c = Serial.read();
    if (c < 0) return;
    uint8_t hdr[5];
    switch (c) {
    case 'P':
        Serial.write('p'); Serial.write(0x01);
        break;
    case 'W': {
        if (!read_exact(hdr, 5)) break;
        uint8_t chip = hdr[0];
        uint16_t addr = (hdr[1] << 8) | hdr[2];
        uint16_t len = (hdr[3] << 8) | hdr[4];
        if (len > MAX_BLOCK) { Serial.write('w'); Serial.write(4); break; }
        if (!read_exact(buf, len)) break;
        uint8_t st = i2c_write(chip, addr, buf, len);
        Serial.write('w'); Serial.write(st);
        break;
    }
    case 'R': {
        if (!read_exact(hdr, 5)) break;
        uint8_t chip = hdr[0];
        uint16_t addr = (hdr[1] << 8) | hdr[2];
        uint16_t len = (hdr[3] << 8) | hdr[4];
        if (len > MAX_BLOCK) len = MAX_BLOCK;
        memset(buf, 0, len);
        uint8_t st = i2c_read(chip, addr, buf, len);
        Serial.write('r'); Serial.write(st); Serial.write(buf, len);
        break;
    }
    case 'S': {
        uint8_t found[16]; uint8_t n = 0;
        for (uint8_t a = 0x08; a < 0x78 && n < sizeof(found); a++) {
            Wire.beginTransmission(a);
            if (Wire.endTransmission(true) == 0) found[n++] = a;
        }
        Serial.write('s'); Serial.write(n); Serial.write(found, n);
        break;
    }
    case 'M': {
        if (!read_exact(hdr, 1)) break;
        spi_mode = hdr[0] == 1;
        if (spi_mode) {
            Wire.end();
            spi_begin();
            uint8_t z[2] = {0, 0};
            for (int i = 0; i < 3; i++) { spi_write(0xF890, z, 2); delayMicroseconds(10); }   // 3 SS pulses -> SPI slave mode
        } else {
            spi_end();
            Wire.begin(); Wire.setClock(I2C_HZ);
        }
        Serial.write('m'); Serial.write((uint8_t)spi_mode);
        break;
    }
    case 'V': {
        // measure what the bus sits at without the Teensy's pull-ups (A4 = pin 18 SDA, A5 = pin 19 SCL)
        Wire.end();
        pinMode(18, INPUT); pinMode(19, INPUT);
        delay(2);
        analogReadResolution(12);
        uint32_t sda = (uint32_t)analogRead(A4) * 3300 / 4095;
        uint32_t scl = (uint32_t)analogRead(A5) * 3300 / 4095;
        Wire.begin(); Wire.setClock(I2C_HZ);
        Serial.write('v');
        Serial.write((uint8_t)(sda >> 8)); Serial.write((uint8_t)sda);
        Serial.write((uint8_t)(scl >> 8)); Serial.write((uint8_t)scl);
        break;
    }
    case 'C': {
        // I2C bus recovery: a slave stuck mid-byte releases SDA after up to 9 clocks
        Wire.end();
        pinMode(19, OUTPUT_OPENDRAIN); pinMode(18, OUTPUT_OPENDRAIN);
        digitalWrite(18, HIGH);
        for (int i = 0; i < 9; i++) { digitalWrite(19, LOW); delayMicroseconds(5); digitalWrite(19, HIGH); delayMicroseconds(5); }
        digitalWrite(18, LOW); delayMicroseconds(5); digitalWrite(19, HIGH); delayMicroseconds(5); digitalWrite(18, HIGH);  // STOP
        Wire.begin(); Wire.setClock(I2C_HZ);
        Serial.write('c');
        break;
    }
    default:
        break;                                 // ignore stray bytes
    }
    Serial.send_now();
}
