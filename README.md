# circuitpython-icm42688

Async CircuitPython SPI driver for the **ICM-42688-P** 6-axis IMU (accelerometer + gyroscope + temperature). Data is read in burst transfers from the sensor's FIFO, using [abusio](https://github.com/kamocat/CircuitPython_Async_Busio) for non-blocking DMA — the CPU is free to run other coroutines while the transfer is in progress.

## Requirements

- CircuitPython 9+ with `busio` DMA support (`CIRCUITPY_BUSIO_NOBLOCK`)
- [`circup`](https://github.com/adafruit/circup) for library installation
- `abusio` — not in the Adafruit bundle; installed via `circup` as shown below

## Wiring

| ICM-42688-P | Pico 2 W (example) | Notes |
|-------------|-------------------|-------|
| VCC | 3V3 | 1.71 – 3.6 V |
| GND | GND | |
| SCK | GP2 | SPI clock |
| SDI | GP3 | MOSI |
| SDO | GP0 | MISO |
| CS | GP1 | Active-low chip select |
| INT1 | — | Optional; not used by this driver |

## Quick start

**1. Install libraries onto your CIRCUITPY drive:**

```bash
# Copy this driver
cp -r circuitpython_icm42688 /media/$USER/CIRCUITPY/lib/

# Install abusio (not in the Adafruit bundle — install directly from source)
circup install --url https://raw.githubusercontent.com/kamocat/CircuitPython_Async_Busio/main/abusio.py
```

**2. Write your `code.py`:**

```python
import asyncio, board, digitalio, abusio
from circuitpython_icm42688 import ICM42688_SPI

cs = digitalio.DigitalInOut(board.GP1)
cs.direction = digitalio.Direction.OUTPUT
cs.value = True

spi = abusio.SPI(board.GP2, board.GP3, board.GP0)
imu = ICM42688_SPI(spi, cs, accel_range=16, gyro_range=2000, odr=100)

async def main():
    await imu.initialize()
    while True:
        for pkt in await imu.drain():
            print(pkt["accel"], pkt["gyro"], pkt["temperature"])
        await asyncio.sleep(0.01)

asyncio.run(main())
```

## Configuration options

All options are keyword arguments to `ICM42688_SPI(spi, cs, ...)`.

### `accel_range` — accelerometer full-scale (default: `2`)

Sets the ±g range. A smaller range gives finer resolution; a larger range supports higher accelerations without clipping.

| Value | Range | Resolution |
|-------|-------|------------|
| `2` | ±2 g | 0.598 mg/LSB |
| `4` | ±4 g | 1.197 mg/LSB |
| `8` | ±8 g | 2.394 mg/LSB |
| `16` | ±16 g | 4.788 mg/LSB |

Output in `pkt["accel"]` is always in **m/s²**.

### `gyro_range` — gyroscope full-scale (default: `250`)

Sets the ±°/s range. A smaller range gives finer resolution; a larger range supports faster rotation without clipping.

| Value | Range | Resolution |
|-------|-------|------------|
| `15.625` | ±15.625 °/s | 0.477 m°/s/LSB |
| `31.25` | ±31.25 °/s | 0.954 m°/s/LSB |
| `62.5` | ±62.5 °/s | 1.907 m°/s/LSB |
| `125` | ±125 °/s | 3.815 m°/s/LSB |
| `250` | ±250 °/s | 7.63 m°/s/LSB |
| `500` | ±500 °/s | 15.26 m°/s/LSB |
| `1000` | ±1000 °/s | 30.52 m°/s/LSB |
| `2000` | ±2000 °/s | 61.04 m°/s/LSB |

Output in `pkt["gyro"]` is always in **rad/s**.

### `odr` — output data rate in Hz (default: `100`)

Controls how often the sensor produces a new sample. The FIFO accumulates samples between `drain()` calls; calling `drain()` less often than the ODR will return multiple packets per call.

| Value | Rate |
|-------|------|
| `12.5` | 12.5 Hz |
| `25` | 25 Hz |
| `50` | 50 Hz |
| `100` | 100 Hz |
| `200` | 200 Hz |
| `1000` | 1000 Hz |
| `2000` | 2000 Hz |
| `4000` | 4000 Hz |
| `8000` | 8000 Hz |
| `16000` | 16000 Hz |
| `32000` | 32000 Hz |

The same ODR is applied to both accel and gyro.

### `baudrate` — SPI clock speed in Hz (default: `8_000_000`)

The ICM-42688-P supports up to **24 MHz** SPI. Reduce this if you experience read errors due to long wires or breadboard capacitance.

## API

### `await imu.initialize()`

Configures the SPI bus, resets the sensor, verifies `WHO_AM_I`, enables accel + gyro in low-noise mode, and starts FIFO streaming. Must be called once before `drain()`.

### `await imu.drain() → list[dict]`

Reads all complete 16-byte packets currently in the FIFO in a single DMA burst. Returns a list (oldest → newest) of dicts:

```python
{
    "accel":       (x, y, z),   # m/s²
    "gyro":        (x, y, z),   # rad/s
    "temperature": float,        # °C
    "timestamp":   int,          # µs, 16-bit free-running counter (wraps every ~65 ms)
}
```

Returns an empty list if no packets are ready yet. Also updates the convenience attributes `imu.accel`, `imu.gyro`, and `imu.temperature` with the values from the last (newest) packet.

### `imu.accel`, `imu.gyro`, `imu.temperature`

Read-only attributes holding the values from the most recent packet returned by `drain()`. Useful when you only care about the latest sample and don't need the full history.

## FIFO behaviour

The sensor is configured in **stream mode**: when the 2 KB FIFO fills up, the oldest packets are silently overwritten. This means `drain()` will never block waiting for the hardware — if you call it too infrequently you lose old data, but you always get the most recent samples.

Each FIFO packet is 16 bytes: 1-byte header + 6 bytes accel + 6 bytes gyro + 1 byte temperature + 2 bytes timestamp. The timestamp is a 16-bit free-running counter at 1 µs resolution that wraps every ~65 ms. Comparing timestamps between consecutive packets gives the exact inter-sample interval; a large gap or non-monotonic jump indicates packets were overwritten before they were read.

## License

MIT
