"""ICM-42688-P async SPI logger — logs FIFO data to SD card.

Uses the Adafruit PiCowbell Adalogger for SD card storage.
The IMU runs on SPI1 (abusio); the SD card runs on SPI0 (busio).
Both are initialised inside main() in a fixed order: SD first, then IMU.

Producer-consumer architecture:
  producer  — drains the IMU FIFO and enqueues (timestamp, packet) tuples
  sd_writer — dequeues packets, formats CSV rows, and flushes to SD card
  heartbeat — prints samples/s and queue-depth diagnostics every second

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
import busio
import digitalio
import sdcardio
import storage

nsamples = 0

# SPI bus object created at module level so the SD card has time to power up
# before sdcardio.SDCard() is called inside main().
sd_spi = busio.SPI(board.GP18, board.GP19, board.GP16)  # SCK, MOSI, MISO
sd_cs = board.GP17

LOG_PATH = "/sd/imu_log.csv"
FLUSH_INTERVAL = 1.0   # seconds between SD flushes
QUEUE_MAXSIZE  = 1024  # max buffered packets; producer blocks here for backpressure

# ── Coroutines ────────────────────────────────────────────────────────────────

async def producer(imu, queue):
    """Drain the IMU FIFO and enqueue (timestamp, packet) tuples."""
    try:
        await imu.initialize()
        while True:
            packets = await imu.drain()
            t = time.monotonic()
            for pkt in packets:
                await queue.put((t, pkt))
    except Exception as e:
        print(f"producer EXCEPTION: {e}")
        import traceback
        traceback.print_exception(type(e), e, e.__traceback__)


async def sd_writer(queue):
    """Dequeue packets, format CSV rows, and flush to SD every FLUSH_INTERVAL."""
    global nsamples
    buf = []
    last_flush = time.monotonic()
    try:
        with open(LOG_PATH, "w") as f:
            f.write("time_s,ax,ay,az,gx,gy,gz,temp_c\n")
            while True:
                t, pkt = await queue.get()
                ax, ay, az = pkt["accel"]
                gx, gy, gz = pkt["gyro"]
                buf.append(
                    f"{t:.4f},"
                    f"{ax:.4f},{ay:.4f},{az:.4f},"
                    f"{gx:.5f},{gy:.5f},{gz:.5f},"
                    f"{pkt['temperature']:.2f}\n"
                )
                nsamples += 1
                now = time.monotonic()
                if now - last_flush >= FLUSH_INTERVAL:
                    if buf:
                        f.write("".join(buf))
                        buf.clear()
                    f.flush()
                    last_flush = now
    except Exception as e:
        print(f"sd_writer EXCEPTION: {e}")
        import traceback
        traceback.print_exception(type(e), e, e.__traceback__)


async def heartbeat(imu, queue):
    """Print samples/s and queue depth every second, FIFO diagnostics every 5 s."""
    global nsamples
    diag_tick = 0
    while True:
        print(f"samples/s: {nsamples}  queue: {queue.qsize()}")
        nsamples = 0
        diag_tick += 1
        if diag_tick >= 5:
            diag_tick = 0
            try:
                cnt = await imu._read_reg(0x2E, 2)
                int_st = await imu._read_reg(0x2D, 1)
                fifo_bytes = ((cnt[0] & 0x1F) << 8) | cnt[1]
                print(f"DIAG: FIFO_COUNTH=0x{cnt[0]:02x} FIFO_COUNTL=0x{cnt[1]:02x} fifo_bytes={fifo_bytes} INT_STATUS=0x{int_st[0]:02x}")
            except Exception as e:
                print(f"DIAG error: {e}")
        await asyncio.sleep(1)


async def main():
    # ── 1. SD card (SPI0 / busio) ─────────────────────────────────────────────
    print("Mounting SD card...")
    sdcard = sdcardio.SDCard(sd_spi, sd_cs)
    print("SDCard OK")
    vfs = storage.VfsFat(sdcard)
    storage.mount(vfs, "/sd")
    print("Mounted /sd")

    # ── 2. IMU (SPI1 / abusio) ────────────────────────────────────────────────
    import abusio
    from circuitpython_icm42688 import ICM42688
    print("Init IMU...")
    imu_cs = digitalio.DigitalInOut(board.GP9)
    imu_cs.direction = digitalio.Direction.OUTPUT
    imu_cs.value = True
    imu_spi = abusio.SPI(board.GP10, board.GP11, board.GP8)  # SCK, MOSI, MISO
    imu = ICM42688(imu_spi, imu_cs, samplerate=32000)
    print("IMU OK. Starting loops.")

    queue = asyncio.Queue(QUEUE_MAXSIZE)
    await asyncio.gather(
        producer(imu, queue),
        sd_writer(queue),
        heartbeat(imu, queue),
    )


asyncio.run(main())
