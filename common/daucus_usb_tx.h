// =====================================================================
//  Daucus — buffered USB CDC output (arduino-pico)
//
//  The core's CDC transmit FIFO is only 256 bytes. That has two effects:
//    * Serial.availableForWrite() can never exceed 256, so waiting for room
//      for a longer line (telemetry ~500 B, flash page dump 515 B) waits
//      forever and nothing is ever sent;
//    * Serial.write() of a longer line blocks until the PC reads it, up to
//      1 s when the PC application hangs — inside the flight loop.
//  Everything therefore goes through this 8 KB ring, which service() drains
//  from loop() by as much as fits without blocking.
// =====================================================================
#ifndef DAUCUS_USB_TX_H
#define DAUCUS_USB_TX_H

#include <Arduino.h>

class DaucusUsbTx : public Print {
public:
    /** Free space in the ring. Telemetry checks it and skips a line if full. */
    size_t room(void) const { return sizeof(_buf) - _n; }

    size_t write(uint8_t c) override { return write(&c, 1); }

    size_t write(const uint8_t *p, size_t len) override
    {
        if (!Serial) { _n = 0; return len; }      // nobody is listening
        if (len > room()) {
            // Only long command replies (PARAM LIST, LOG LIST) get here
            const uint32_t t0 = millis();
            while (len > room() && Serial && (uint32_t)(millis() - t0) < 50u) service();
            if (len > room()) return 0;           // drop whole line, never a part
        }
        for (size_t i = 0; i < len; i++) {
            _buf[(_tail + _n) % sizeof(_buf)] = p[i];
            _n++;
        }
        return len;
    }
    using Print::write;

    void service(void)
    {
        if (_n == 0) return;
        if (!Serial) { _n = 0; return; }
        const int avail = Serial.availableForWrite();
        if (avail <= 0) return;
        size_t k = _n;
        if (k > (size_t)avail)          k = (size_t)avail;
        if (k > sizeof(_buf) - _tail)   k = sizeof(_buf) - _tail;
        k = Serial.write(_buf + _tail, k);
        _tail = (_tail + k) % sizeof(_buf);
        _n   -= k;
    }

private:
    uint8_t _buf[8192];
    size_t  _tail = 0;
    size_t  _n    = 0;
};

#endif // DAUCUS_USB_TX_H
