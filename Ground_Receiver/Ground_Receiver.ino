// =====================================================================
//  Daucus — LoRa 433 MHz Ground Receiver
//
//  Receives Daucus_FC telemetry packets (daucus_tlm_t, 64 B, CRC16) and
//  forwards them as JSON lines ("L {...}") over USB Serial to
//  Diagnostics/daucus_diag.py.
//
//  Supports TWO boards via RECEIVER_BOARD_DAUCUS:
//    0 = Raspberry Pi Pico 2 (same pinout as Daidalos Ground Station)
//    1 = Second Daucus XIAO RP2350 PCB (uses its onboard Ra-02 on SPI1)
// =====================================================================

#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <math.h>
#include <string.h>

#include "daucus_protocol.h"

#ifndef RECEIVER_BOARD_DAUCUS
#  define RECEIVER_BOARD_DAUCUS 0
#endif

#if RECEIVER_BOARD_DAUCUS
// Second Daucus XIAO RP2350 PCB (hardware/Daucus-12-24.enet)
static const uint8_t RX_PIN_SCK  = 10;
static const uint8_t RX_PIN_MOSI = 11;
static const uint8_t RX_PIN_MISO = 12;
static const uint8_t RX_PIN_CS   = 20;
static const uint8_t RX_PIN_RST  = 21;
static const uint8_t RX_PIN_DIO0 = 6;
#else
// Daidalos Pico 2 Ground Station (SPI1)
static const uint8_t RX_PIN_MISO = 12;
static const uint8_t RX_PIN_CS   = 11;
static const uint8_t RX_PIN_SCK  = 14;
static const uint8_t RX_PIN_MOSI = 15;
static const uint8_t RX_PIN_RST  = 20;
static const uint8_t RX_PIN_DIO0 = 21;
#endif

static uint32_t s_rx_ok  = 0;
static uint32_t s_rx_bad = 0;
static bool     s_lora_ok = false;
static long     s_freq_hz = (long)DAUCUS_LORA_FREQ_HZ;

static void handle_cmd(char *line)
{
    while (*line == ' ' || *line == '\t') line++;
    if (!strncmp(line, "PING", 4)) {
        Serial.printf("OK PONG Ground_Receiver fw=%d lora=%d\n", DAUCUS_FW_VERSION, s_lora_ok ? 1 : 0);
    } else if (!strncmp(line, "FREQ ", 5)) {
        const float mhz = (float)atof(line + 5);
        if (mhz >= 430.0f && mhz <= 440.0f) {
            s_freq_hz = (long)lrintf(mhz * 1e6f);
            if (s_lora_ok) {
                LoRa.idle();
                LoRa.setFrequency(s_freq_hz);
            }
            Serial.printf("OK FREQ %.3f\n", (double)mhz);
        } else {
            Serial.println("ERR FREQ range 430..440");
        }
    }
}

static void radio_begin(void)
{
    s_lora_ok = LoRa.begin(s_freq_hz) != 0;
    if (!s_lora_ok) return;
    LoRa.setSpreadingFactor(DAUCUS_LORA_SF);
    LoRa.setSignalBandwidth((long)DAUCUS_LORA_BW_HZ);
    LoRa.setCodingRate4(DAUCUS_LORA_CR4);
    LoRa.setPreambleLength(DAUCUS_LORA_PREAMBLE);
    LoRa.enableCrc();
}

void setup()
{
    Serial.begin(115200);
    SPI1.setRX(RX_PIN_MISO);
    SPI1.setTX(RX_PIN_MOSI);
    SPI1.setSCK(RX_PIN_SCK);
    SPI1.begin();

    LoRa.setSPI(SPI1);
    LoRa.setPins(RX_PIN_CS, RX_PIN_RST, RX_PIN_DIO0);
    radio_begin();
}

void loop()
{
    static char cmdbuf[64];
    static uint8_t cmdn = 0;
    while (Serial.available()) {
        const char c = (char)Serial.read();
        if (c == '\r' || c == '\n') {
            if (cmdn > 0) { cmdbuf[cmdn] = '\0'; handle_cmd(cmdbuf); cmdn = 0; }
        } else if (cmdn < sizeof(cmdbuf) - 1u) {
            cmdbuf[cmdn++] = c;
        } else {
            cmdn = 0;
        }
    }

    if (!s_lora_ok) {
        static uint32_t last_try = 0;
        if ((uint32_t)(millis() - last_try) >= 3000u) {
            radio_begin();
            last_try = millis();
        }
        return;
    }

    const int sz = LoRa.parsePacket();
    if (sz <= 0) return;

    if (sz == (int)sizeof(daucus_tlm_t)) {
        daucus_tlm_t p;
        LoRa.readBytes((uint8_t *)&p, sizeof(p));
        if (daucus_tlm_valid(&p)) {
            s_rx_ok++;
            const int   rssi = LoRa.packetRssi();
            const float snr  = LoRa.packetSnr();
            const float qx = p.qx / 32767.0f;
            const float qy = p.qy / 32767.0f;
            const float qz = p.qz / 32767.0f;
            const float qw = sqrtf(fmaxf(0.0f, 1.0f - qx*qx - qy*qy - qz*qz));
            Serial.printf(
                "L {\"seq\":%u,\"t\":%lu,\"st\":%u,\"fl\":%u,"
                "\"p\":[%.1f,%.1f,%.2f],\"maxh\":%.2f,\"v\":[%.2f,%.2f,%.2f],"
                "\"q\":[%.4f,%.4f,%.4f,%.4f],\"ag\":%.2f,\"bp\":%lu,\"temp\":%.1f,"
                "\"gps\":[%ld,%ld,%u,%.1f],\"tvc\":[%.1f,%.1f],"
                "\"exp\":[%u,%u,%.1f],\"rssi\":%d,\"snr\":%.1f,\"rx\":[%lu,%lu]}\n",
                (unsigned)p.seq, (unsigned long)p.t_ms, (unsigned)p.state, (unsigned)p.flags,
                (double)(p.px_dm * 0.1f), (double)(p.py_dm * 0.1f), (double)(p.alt_cm * 0.01f),
                (double)(p.max_alt_cm * 0.01f),
                (double)(p.vx_cms * 0.01f), (double)(p.vy_cms * 0.01f), (double)(p.vz_cms * 0.01f),
                (double)qw, (double)qx, (double)qy, (double)qz,
                (double)(p.accel_mg * 0.001f), (unsigned long)p.pressure_pa, (double)(p.temp_c_x10 * 0.1f),
                (long)p.lat_1e7, (long)p.lon_1e7, (unsigned)p.gps_sats, (double)(p.gps_hdop_x10 * 0.1f),
                (double)(p.tvc_x_ddeg * 0.1f), (double)(p.tvc_y_ddeg * 0.1f),
                (unsigned)p.exp_flags, (unsigned)p.exp_rms_uv, (double)(p.exp_freq_x10 * 0.1f),
                rssi, (double)snr, (unsigned long)s_rx_ok, (unsigned long)s_rx_bad);
        } else {
            s_rx_bad++;
        }
    } else {
        while (LoRa.available()) (void)LoRa.read();
        s_rx_bad++;
    }
}
