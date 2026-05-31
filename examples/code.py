"""ICM-42688-P async SPI logger -- logs FIFO data to SD card.

Uses the Adafruit PiCowbell Adalogger for SD card storage.
The IMU runs on SPI1 (abusio); the SD card runs on SPI0 (busio).
Both are initialised inside main() in a fixed order: SD first, then IMU.

Producer-consumer architecture:
  producer  -- drains the IMU FIFO and enqueues (timestamp, packet) tuples
  sd_writer -- dequeues packets and writes CSV rows directly (no flush batching)
  heartbeat -- prints samples/s and queue-depth diagnostics every second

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
"""

import asyncio
import time

import board
import busio
import digitalio
import sdcardio
import storage

nsamples = 0

sd_spi = busio.SPI(board.GP18, board.GP19, board.GP16)  # SCK, MOSI, MISO
sd_cs = board.GP17

LOG_PATH = "/sd/imu_log.csv"
QUEUE_MAXSIZE = 1024  # max buffered packets; producer blocks here for backpressure

# -- Minimal async queue (CircuitPython asyncio has no Queue) -----------------

class Queue:
    def __init__(self, maxsize=0):
        self._maxsize = maxsize
        self._items = []

    def qsize(self):
        return len(self._items)

    async def put(self, item):
        if self._maxsize > 0:
            while len(self._items) >= self._maxsize:
                await asyncio.sleep(0)
        self._items.append(item)

    async def get(self):
        while not self._items:
            await asyncio.sleep(0)
        return self._items.pop(0)

# -- Shared instrumentation ---------------------------------------------------

stats = {
    "drains":      0,   # number of drain() calls
    "drain_empty": 0,   # drain() calls that returned 0 packets
    "drain_max":   0,   # largest single drain (packets)
    "queue_full":  0,   # times queue.put() had to wait (queue was full)
}

# -- Coroutines ---------------------------------------------------------------

async def producer(imu, queue):
    """Drain the IMU FIFO and enqueue (timestamp, packet) tuples."""
    try:
        await imu.initialize()
        while True:
            packets = await imu.drain()
            t = time.monotonic()
            stats["drains"] += 1
            n = len(packets)
            if n == 0:
                stats["drain_empty"] += 1
            if n > stats["drain_max"]:
                stats["drain_max"] = n
            for pkt in packets:
                if queue.qsize() >= QUEUE_MAXSIZE - 1:
                    stats["queue_full"] += 1
                await queue.put((t, pkt))
            await asyncio.sleep(0)
    except Exception as e:
        print(f"producer EXCEPTION: {e}")
        import traceback
        traceback.print_exception(type(e), e, e.__traceback__)


async def sd_writer(queue):
    """Dequeue packets and write CSV rows directly to the file."""
    global nsamples
    try:
        with open(LOG_PATH, "w") as f:
            f.write("time_s,ax,ay,az,gx,gy,gz,temp_c\n")
            while True:
                t, pkt = await queue.get()
                ax, ay, az = pkt["accel"]
                gx, gy, gz = pkt["gyro"]
                f.write(
                    f"{t:.4f},"
                    f"{ax:.4f},{ay:.4f},{az:.4f},"
                    f"{gx:.5f},{gy:.5f},{gz:.5f},"
                    f"{pkt['temperature']:.2f}\n"
                )
                nsamples += 1
    except Exception as e:
        print(f"sd_writer EXCEPTION: {e}")
        import traceback
        traceback.print_exception(type(e), e, e.__traceback__)


async def heartbeat(imu, queue):
    """Print samples/s and instrumentation stats every second."""
    global nsamples
    while True:
        await asyncio.sleep(1)
        s = dict(stats)
        for k in stats:
            stats[k] = 0
        print(
            f"samples/s={nsamples}  queue={queue.qsize()}/{QUEUE_MAXSIZE}  "
            f"drains={s['drains']} empty={s['drain_empty']} max_pkt={s['drain_max']}  "
            f"q_full={s['queue_full']}"
        )
        nsamples = 0


async def main():
    print("Mounting SD card...")
    sdcard = sdcardio.SDCard(sd_spi, sd_cs)
    print("SDCard OK")
    vfs = storage.VfsFat(sdcard)
    storage.mount(vfs, "/sd")
    print("Mounted /sd")

    import abusio
    from circuitpython_icm42688 import ICM42688
    print("Init IMU...")
    imu_cs = digitalio.DigitalInOut(board.GP9)
    imu_cs.direction = digitalio.Direction.OUTPUT
    imu_cs.value = True
    imu_spi = abusio.SPI(board.GP10, board.GP11, board.GP8)  # SCK, MOSI, MISO
    imu = ICM42688(imu_spi, imu_cs, samplerate=32000)
    print("IMU OK. Starting loops.")

    queue = Queue(QUEUE_MAXSIZE)
    await asyncio.gather(
        producer(imu, queue),
        sd_writer(queue),
        heartbeat(imu, queue),
    )


asyncio.run(main())
