"""ICM-42688-P async SPI logger — logs FIFO data to SD card.

Uses the Adafruit PiCowbell Adalogger for SD card storage.
The IMU runs on SPI1; the Adalogger SD card runs on SPI0.
Both buses operate concurrently via asyncio.

Wiring (Pico 2 W / RP2350):
  ICM-42688-P (SPI1)  →  Pico
  VCC                 →  3V3
  GND                 →  GND
  SCK                 →  GP10
  SDI (MOSI)          →  GP11
  SDO (MISO)          →  GP8
  CS                  →  GP9

  PiCowbell Adalogger SD (SPI0)  →  Pico
  SCK                            →  GP18
  MOSI                           →  GP19
  MISO                           →  GP16
  CS                             →  GP17
"""

import asyncio
import time

import board
import digitalio
import sdcardio
import storage

import abusio
from circuitpython_icm42688 import ICM42688_SPI

# ── SPI1: IMU ─────────────────────────────────────────────────────────────────
imu_cs = digitalio.DigitalInOut(board.GP9)
imu_cs.direction = digitalio.Direction.OUTPUT
imu_cs.value = True

imu_spi = abusio.SPI(board.GP10, board.GP11, board.GP8)  # SCK, MOSI, MISO
imu = ICM42688_SPI(imu_spi, imu_cs, accel_range=16, gyro_range=2000, odr=100)

# ── SPI0: Adalogger SD card ───────────────────────────────────────────────────
sd_spi = abusio.SPI(board.GP18, board.GP19, board.GP16)  # SCK, MOSI, MISO
sd_cs = digitalio.DigitalInOut(board.GP17)
sdcard = sdcardio.SDCard(sd_spi, sd_cs)
vfs = storage.VfsFat(sdcard)
storage.mount(vfs, "/sd")

LOG_PATH = "/sd/imu_log.csv"
FLUSH_INTERVAL = 1.0  # seconds between SD flushes

# ── Coroutines ────────────────────────────────────────────────────────────────
async def sensor_loop():
    """Drain the IMU FIFO, log each packet to the SD card as CSV."""
    await imu.initialize()
    with open(LOG_PATH, "w") as f:
        f.write("time_s,ax,ay,az,gx,gy,gz,temp_c\n")
        last_flush = time.monotonic()
        while True:
            packets = await imu.drain()
            t = time.monotonic()
            for pkt in packets:
                ax, ay, az = pkt["accel"]
                gx, gy, gz = pkt["gyro"]
                f.write(
                    f"{t:.4f},"
                    f"{ax:.4f},{ay:.4f},{az:.4f},"
                    f"{gx:.5f},{gy:.5f},{gz:.5f},"
                    f"{pkt['temperature']:.2f}\n"
                )
            if t - last_flush >= FLUSH_INTERVAL:
                f.flush()
                last_flush = t
            await asyncio.sleep(0.01)


async def heartbeat():
    """Prints periodically to show other tasks run during SD writes."""
    while True:
        print("logging…")
        await asyncio.sleep(1)


async def main():
    await asyncio.gather(sensor_loop(), heartbeat())


asyncio.run(main())


asyncio.run(main())
