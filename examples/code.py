"""ICM-42688-P async SPI logger -- asyncfat edition.

Key differences from the sdcardio/VfsFat version:
  - SD card SPI uses abusio.SPI (DMA-backed) instead of busio.SPI
  - File writes go through asyncfat instead of FatFS / storage.VfsFat
  - await f.write() yields to the event loop during each DMA transfer,
    so the IMU producer can drain the FIFO concurrently with SD writes
  - CSV rows are buffered locally; a sector-sized (512-byte) flush is
    issued as a single awaited write, minimising DMA round-trips

Performance stats printed by heartbeat every second:
  samples/s  -- IMU packets logged
  flushes/s  -- 512-byte sector writes issued to the SD card
  write_ms   -- cumulative milliseconds spent inside await f.write()
  write_KB/s -- effective SD write throughput (flushed bytes / write_ms)
  queue      -- current / max queue depth
  q_full     -- times the producer stalled waiting for queue space

Wiring (Pico 2 W / RP2350):
  ICM-42688-P (SPI1)  ->  Pico
  VCC                 ->  3V3
  GND                 ->  GND
  SCK                 ->  GP10
  SDI (MOSI)          ->  GP11
  SDO (MISO)          ->  GP8
  CS                  ->  GP9

  PiCowbell Adalogger SD (SPI0)  ->  Pico
  SCK                            ->  GP18
  MOSI                           ->  GP19
  MISO                           ->  GP16
  CS                             ->  GP17

SD card must be pre-formatted with the asyncfat test image.
Run: python3 tests/make_fat32_img.py fat32.img && dd if=fat32.img of=/dev/sdX
The file /imu_log.csv will be created (and truncated to zero) on each boot.
"""

import asyncio
import time

import asdcardio
import abusio
import board
import digitalio

import asyncfat

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

SAMPLERATE    = 1000          # IMU ODR in Hz
QUEUE_MAXSIZE = 256           # ~64 KB at ~250 bytes/packet; covers >200 ms of 1 kHz data
# 4 KiB flush size = 8 sectors per CMD25 multi-block write.
# Each write triggers one SD internal erase/program cycle regardless of size;
# batching 8 sectors amortises that latency 8× vs 512-byte single-sector writes.
FLUSH_SIZE    = 4096
LOG_PATH      = "/imu_log.csv"
SD_BAUDRATE   = 25_000_000    # 25 MHz — SD SPI standard speed mode max

# ---------------------------------------------------------------------------
# Performance counters  (reset each heartbeat interval)
# ---------------------------------------------------------------------------

_perf = {
    "samples":    0,
    "flushes":    0,
    "write_ns":   0,
    "bytes_out":  0,
    "drains":     0,
    "drain_empty":0,
    "drain_max":  0,
    "queue_full": 0,
}

# Last error from each coroutine, kept for heartbeat to repeat.
_errors = {"producer": None, "sd_writer": None}

# ---------------------------------------------------------------------------
# Minimal async queue
# ---------------------------------------------------------------------------

class Queue:
    def __init__(self, maxsize=0):
        self._maxsize = maxsize
        self._items   = []

    def qsize(self):
        return len(self._items)

    async def put(self, item):
        if self._maxsize > 0:
            while len(self._items) >= self._maxsize:
                _perf["queue_full"] += 1
                await asyncio.sleep(0)
        self._items.append(item)

    async def get(self):
        while not self._items:
            await asyncio.sleep(0)
        return self._items.pop(0)

# ---------------------------------------------------------------------------
# Coroutines
# ---------------------------------------------------------------------------

async def producer(imu, queue):
    """Drain the IMU FIFO and enqueue (timestamp, packet) tuples."""
    try:
        await imu.initialize()
        while True:
            packets = await imu.drain()
            t = time.monotonic()
            _perf["drains"] += 1
            n = len(packets)
            if n == 0:
                _perf["drain_empty"] += 1
            if n > _perf["drain_max"]:
                _perf["drain_max"] = n
            for pkt in packets:
                await queue.put((t, pkt))
            await asyncio.sleep(0)
    except Exception as e:
        print(f"producer EXCEPTION: {e}")
        import traceback
        traceback.print_exception(type(e), e, e.__traceback__)


async def sd_writer(sd, queue):
    """Dequeue IMU packets, buffer into 512-byte chunks, flush via asyncfat.

    Each await f.write() call yields to the event loop during the DMA
    transfer, allowing the producer to drain the FIFO concurrently.
    """
    try:
        f = await asyncfat.async_open(sd, LOG_PATH, "w")
        # Write CSV header, padded to a full cluster (FLUSH_SIZE bytes) so that
        # every subsequent write is cluster-aligned and asyncfat can issue a
        # single CMD25 multi-block write for the entire cluster at once.
        header_raw = b"time_s,ax,ay,az,gx,gy,gz,temp_c\n"
        header = header_raw + b"\x00" * (FLUSH_SIZE - len(header_raw))
        await f.write(header)

        # Use a staging buffer: accumulate row bytes, flush full sectors.
        # CircuitPython bytearray doesn't support slice deletion, so we keep
        # a separate bytearray for the current in-progress sector and a list
        # of overflow bytes.
        sector_buf = bytearray(FLUSH_SIZE)
        sector_pos = 0   # bytes written into sector_buf so far

        while True:
            t, pkt = await queue.get()
            ax, ay, az = pkt["accel"]
            gx, gy, gz = pkt["gyro"]
            row = (
                f"{t:.4f},"
                f"{ax:.4f},{ay:.4f},{az:.4f},"
                f"{gx:.5f},{gy:.5f},{gz:.5f},"
                f"{pkt['temperature']:.2f}\n"
            ).encode()
            _perf["samples"] += 1

            # Fill sector_buf with bytes from row, flushing each time it's full.
            src_off = 0
            while src_off < len(row):
                can = min(FLUSH_SIZE - sector_pos, len(row) - src_off)
                sector_buf[sector_pos: sector_pos + can] = row[src_off: src_off + can]
                sector_pos += can
                src_off    += can
                if sector_pos == FLUSH_SIZE:
                    t0 = time.monotonic_ns()
                    await f.write(bytes(sector_buf))
                    _perf["write_ns"]  += time.monotonic_ns() - t0
                    _perf["flushes"]   += 1
                    _perf["bytes_out"] += FLUSH_SIZE
                    sector_pos = 0

    except Exception as e:
        _errors["sd_writer"] = f"{type(e).__name__}: {e}"
        print(f"sd_writer EXCEPTION: {_errors['sd_writer']}")
        import traceback
        traceback.print_exception(type(e), e, e.__traceback__)


async def heartbeat(queue):
    """Print performance stats every second."""
    while True:
        await asyncio.sleep(1)
        p = dict(_perf)
        for k in _perf:
            _perf[k] = 0

        write_ms = p["write_ns"] / 1_000_000
        if write_ms > 0:
            throughput = (p["bytes_out"] / 1024) / (write_ms / 1000)
        else:
            throughput = 0.0

        print(
            f"samples/s={p['samples']}  "
            f"flushes/s={p['flushes']}  "
            f"write_ms={write_ms:.1f}  "
            f"write_KB/s={throughput:.1f}  "
            f"queue={queue.qsize()}/{QUEUE_MAXSIZE}  "
            f"q_full={p['queue_full']}  "
            f"drains={p['drains']} empty={p['drain_empty']} max={p['drain_max']}"
        )
        for who, err in _errors.items():
            if err:
                print(f"  !! {who}: {err}")


async def main():
    # SD card on SPI0 via abusio (DMA-backed async SPI)
    print("Init SD card (asdcardio)...")
    sd_spi = abusio.SPI(board.GP18, board.GP19, board.GP16)
    sd = asdcardio.ASdCard(sd_spi, board.GP17, baudrate=SD_BAUDRATE)
    print(f"SD OK — {sd.count()} sectors @ {SD_BAUDRATE//1_000_000} MHz")

    # IMU on SPI1 via abusio
    from circuitpython_icm42688 import ICM42688
    print("Init IMU...")
    imu_cs = digitalio.DigitalInOut(board.GP9)
    imu_cs.direction = digitalio.Direction.OUTPUT
    imu_cs.value = True
    imu_spi = abusio.SPI(board.GP10, board.GP11, board.GP8)
    imu = ICM42688(imu_spi, imu_cs, samplerate=SAMPLERATE)
    print(f"IMU OK @ {SAMPLERATE} sps. Starting loops.")

    queue = Queue(QUEUE_MAXSIZE)
    await asyncio.gather(
        producer(imu, queue),
        sd_writer(sd, queue),
        heartbeat(queue),
    )


asyncio.run(main())
