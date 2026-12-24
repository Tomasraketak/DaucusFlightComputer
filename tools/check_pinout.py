#!/usr/bin/env python3
"""Compare the pin constants in the firmware with the EasyEDA netlists.

Every GPIO constant is followed from the XIAO pad through its net to the pin of
the peripheral it is supposed to drive. Exits with 1 on any mismatch (CI).
"""
import json
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent

# XIAO RP2350 footprint pad -> RP2350 GPIO (Seeed pinout, D0..D18)
XIAO_PAD_GPIO = {
    1: 26, 2: 27, 3: 28, 4: 5, 5: 6, 6: 7, 7: 0, 8: 1, 9: 2, 10: 4, 11: 3,
    15: 21, 16: 20, 17: 17, 18: 16, 19: 11, 20: 12, 21: 10, 22: 9,
}

MAIN = {  # firmware constant -> [(designator, pin), ...]
    "DAUCUS_PIN_IMU_SCK": [("U28", 8)], "DAUCUS_PIN_IMU_MOSI": [("U28", 9)],
    "DAUCUS_PIN_IMU_MISO": [("U28", 10)], "DAUCUS_PIN_IMU_CS": [("U28", 7)],
    "DAUCUS_PIN_I2C_SDA": [("U28", 5), ("I2C", 3)],
    "DAUCUS_PIN_I2C_SCL": [("U28", 4), ("I2C", 4)],
    "DAUCUS_PIN_GPS_TX": [("GPS", 3), ("uGPS", 3)],
    "DAUCUS_PIN_GPS_RX": [("GPS", 2), ("uGPS", 4)],
    "DAUCUS_PIN_LORA_SCK": [("LORA1", 12)], "DAUCUS_PIN_LORA_MISO": [("LORA1", 13)],
    "DAUCUS_PIN_LORA_MOSI": [("LORA1", 14)], "DAUCUS_PIN_LORA_CS": [("LORA1", 15)],
    "DAUCUS_PIN_LORA_RST": [("LORA1", 4)], "DAUCUS_PIN_LORA_DIO0": [("LORA1", 5)],
    "DAUCUS_PIN_SERVO1": [("SR1_5V1", 3)], "DAUCUS_PIN_SERVO2": [("SR1_5V1", 6)],
    "DAUCUS_PIN_RGB": [("R3", 1), ("SR1_5V1", 9)],
    "DAUCUS_PIN_BUZZER": [("BUZZER1", 1), ("SR1_5V1", 12)],
    "DAUCUS_PIN_TRH": [("TRH1", 1), ("TRH2", 1), ("R5", 2)],
}
RECEIVER = {
    "RX_PIN_SCK": [("LORA1", 12)], "RX_PIN_MISO": [("LORA1", 13)],
    "RX_PIN_MOSI": [("LORA1", 14)], "RX_PIN_CS": [("LORA1", 15)],
    "RX_PIN_RST": [("LORA1", 4)], "RX_PIN_DIO0": [("LORA1", 5)],
}
EXPERIMENT = {
    "EXP_PIN_SPI_SCK": [("U1", 4), ("U2", 4), ("U4", 6)],
    "EXP_PIN_SPI_MOSI": [("U1", 3), ("U2", 3), ("U4", 5)],
    "EXP_PIN_SPI_MISO": [("U1", 2), ("U2", 2), ("U4", 2)],
    "EXP_PIN_FLASH_CS": [("U4", 1)],
    "EXP_PIN_ADC1_CS": [("U1", 5)], "EXP_PIN_ADC1_DRDY": [("U1", 1)],
    "EXP_PIN_ADC2_CS": [("U2", 5)], "EXP_PIN_ADC2_DRDY": [("U2", 1)],
    "EXP_PIN_I2C_SDA": [("I1", 3), ("I2", 3)], "EXP_PIN_I2C_SCL": [("I1", 4), ("I2", 4)],
}


def load_netlist(path):
    parts = {}
    for c in json.loads(path.read_text(encoding="utf-8"))["components"].values():
        pins = {int(n): p["net"] for n, p in c["pinInfoMap"].items()}
        parts.setdefault(c["props"]["Designator"], []).append(pins)
    return parts


def check(sketch, netlist, mcu, table):
    text = (ROOT / sketch).read_text(encoding="utf-8")
    parts = load_netlist(ROOT / netlist)
    pad_net = parts[mcu][0]
    bad = 0
    for const, targets in table.items():
        m = re.search(rf"\b{const}\s*=\s*(\d+)\s*;", text)
        gpio = int(m.group(1)) if m else None
        nets = {pad_net[p] for p, g in XIAO_PAD_GPIO.items() if g == gpio}
        for ref, pin in targets:
            for pins in parts.get(ref, [{}]):
                if not pins.get(pin) or {pins[pin]} != nets:
                    print(f"FAIL  {sketch}: {const}=GPIO{gpio} is net {nets or '-'}, "
                          f"but {ref}.{pin} is {pins.get(pin)!r}")
                    bad += 1
    print(f"{'OK   ' if not bad else 'FAIL '} {sketch}: {len(table)} pins against {netlist}")
    return bad


if __name__ == "__main__":
    n = check("Daucus_FC/Daucus_FC.ino", "hardware/Daucus-12-24.enet", "U30", MAIN)
    n += check("Ground_Receiver/Ground_Receiver.ino", "hardware/Daucus-12-24.enet", "U30", RECEIVER)
    n += check("Experiment_Flutter/Experiment_Flutter.ino", "hardware/experiment-12-24.enet", "U3", EXPERIMENT)
    sys.exit(1 if n else 0)
