"""ICM-42688-P async SPI simpletest.

Demonstrates cooperative multitasking: the sensor drain loop and a heartbeat
task run concurrently via asyncio.gather(). While the DMA transfer is in
progress the CPU is free to run other coroutines.

Wiring (Pico 2 W / RP2350):
  ICM-42688-P  →  Pico
  VCC          →  3V3
  GND          →  GND
  SCK          →  GP18
  SDI (MOSI)   →  GP19
  SDO (MISO)   →  GP16
  CS           →  GP17
"""

import asyncio

import board
import digitalio

import abusio
from circuitpython_icm42688 import ICM42688_SPI

# ── Hardware setup ────────────────────────────────────────────────────────────
cs = digitalio.DigitalInOut(board.GP17)
cs.direction = digitalio.Direction.OUTPUT
cs.value = True  # deselect

spi = abusio.SPI(board.GP18, board.GP19, board.GP16)  # SCK, MOSI, MISO
imu = ICM42688_SPI(spi, cs, accel_range=16, gyro_range=2000, odr=100)


# ── Coroutines ────────────────────────────────────────────────────────────────
async def sensor_loop():
    """Drain the IMU FIFO at ~10 ms intervals and print each packet."""
    await imu.initialize()
    while True:
        packets = await imu.drain()
        for pkt in packets:
            ax, ay, az = pkt["accel"]
            gx, gy, gz = pkt["gyro"]
            print(
                f"accel=({ax:.2f}, {ay:.2f}, {az:.2f}) m/s²  "
                f"gyro=({gx:.3f}, {gy:.3f}, {gz:.3f}) rad/s  "
                f"temp={pkt['temperature']:.1f}°C"
            )
        await asyncio.sleep(0.01)


async def heartbeat():
    """Simple proof that other tasks keep running during DMA transfers."""
    while True:
        print("♥")
        await asyncio.sleep(1)


async def main():
    await asyncio.gather(sensor_loop(), heartbeat())


asyncio.run(main())
