"""ICM-42688-P hardware integration tests.

Deploy as ``code.py`` on the Pico 2W, or paste into the REPL.
Device must be flat and stationary during the test run.

Wiring (matches examples/test.py):
  GP8  → MISO (SDO)
  GP9  → CS
  GP10 → SCK
  GP11 → MOSI (SDI)

Expected output (all passing):
  ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
   ICM-42688-P hardware tests
  ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
  [PASS] WHO_AM_I
  [PASS] gravity
  ...
  ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
"""

import asyncio
import math
import time

import board
import digitalio

import abusio
from circuitpython_icm42688 import ICM42688

# ── Hardware — created once, shared across all tests ─────────────────────────
_cs = digitalio.DigitalInOut(board.GP9)
_cs.direction = digitalio.Direction.OUTPUT
_cs.value = True
_spi = abusio.SPI(board.GP10, board.GP11, board.GP8)  # SCK, MOSI, MISO


def _make_imu(**kwargs):
    return ICM42688(_spi, _cs, **kwargs)


async def _run(name, coro):
    try:
        await coro
        print(f"[PASS] {name}")
    except AssertionError as e:
        print(f"[FAIL] {name}: {e}")
    except Exception as e:
        print(f"[FAIL] {name}: {type(e).__name__}: {e}")


# ── 2.1 Connectivity ──────────────────────────────────────────────────────────

async def test_who_am_i():
    imu = _make_imu()
    await imu.initialize()  # raises RuntimeError if WHO_AM_I != 0x47


# ── 2.2 Sensor output sanity (device flat, stationary) ───────────────────────

async def test_gravity():
    imu = _make_imu()
    await imu.initialize()
    await asyncio.sleep(0.2)
    await imu.drain()
    ax, ay, az = imu.accel
    peak = max(abs(ax), abs(ay), abs(az))
    assert peak > 7.5,  f"no axis > 7.5 m/s²  ({ax:.2f}, {ay:.2f}, {az:.2f})"
    assert peak < 12.0, f"gravity axis > 12.0 m/s² ({ax:.2f}, {ay:.2f}, {az:.2f})"


async def test_gyro_at_rest():
    imu = _make_imu()
    await imu.initialize()
    await asyncio.sleep(0.2)
    await imu.drain()
    gx, gy, gz = imu.gyro
    limit = 0.05  # rad/s
    assert abs(gx) < limit, f"gx={gx:.4f} rad/s exceeds ±{limit}"
    assert abs(gy) < limit, f"gy={gy:.4f} rad/s exceeds ±{limit}"
    assert abs(gz) < limit, f"gz={gz:.4f} rad/s exceeds ±{limit}"


async def test_temperature():
    imu = _make_imu()
    await imu.initialize()
    await asyncio.sleep(0.1)
    await imu.drain()
    assert 10.0 < imu.temperature < 60.0, f"temperature={imu.temperature:.1f}°C out of range"


# ── 2.3 Sample rate ───────────────────────────────────────────────────────────

async def test_odr_100():
    imu = _make_imu(samplerate=100)
    await imu.initialize()
    await asyncio.sleep(0.3)
    pkts = await imu.drain()
    assert 20 <= len(pkts) <= 40, f"expected 20–40 packets at ODR=100/300 ms, got {len(pkts)}"


async def test_odr_1000():
    imu = _make_imu(samplerate=1000)
    await imu.initialize()
    await asyncio.sleep(0.1)
    pkts = await imu.drain()
    assert 80 <= len(pkts) <= 120, f"expected 80–120 packets at ODR=1000/100 ms, got {len(pkts)}"


# ── 2.4 Full-scale range sweep ────────────────────────────────────────────────

async def test_accel_ranges():
    for rng in (2, 4, 8, 16):
        imu = _make_imu(accel_range=rng)
        await imu.initialize()
        await asyncio.sleep(0.1)
        await imu.drain()
        ax, ay, az = imu.accel
        assert max(abs(ax), abs(ay), abs(az)) > 5.0, \
            f"accel_range={rng}g: no gravity axis > 5 m/s² ({ax:.2f}, {ay:.2f}, {az:.2f})"


async def test_gyro_ranges():
    pi = math.pi
    for rng in (250, 2000):
        imu = _make_imu(gyro_range=rng)
        await imu.initialize()
        await asyncio.sleep(0.1)
        await imu.drain()
        fs = rng * pi / 180.0
        gx, gy, gz = imu.gyro
        for v, label in ((gx, "gx"), (gy, "gy"), (gz, "gz")):
            assert abs(v) < fs, f"gyro_range={rng}: {label}={v:.3f} rad/s exceeds FS={fs:.3f}"


# ── 2.5 AAF configuration ─────────────────────────────────────────────────────

async def test_aaf_auto_low_rate():
    imu = _make_imu(samplerate=100, aaf=None)
    await imu.initialize()
    await asyncio.sleep(0.1)
    pkts = await imu.drain()
    assert len(pkts) > 0, "no packets with aaf=auto, samplerate=100"


async def test_aaf_explicit():
    imu = _make_imu(samplerate=1000, aaf=500)
    await imu.initialize()
    await asyncio.sleep(0.05)
    pkts = await imu.drain()
    assert len(pkts) > 0, "no packets with aaf=500, samplerate=1000"


async def test_aaf_high_rate():
    imu = _make_imu(samplerate=8000, aaf=1000)
    await imu.initialize()  # just verify no exception


# ── 2.6 FIFO overflow recovery ────────────────────────────────────────────────

async def test_fifo_overflow():
    imu = _make_imu(samplerate=1000)
    await imu.initialize()
    await asyncio.sleep(0.5)   # well beyond FIFO capacity and timestamp rollover
    pkts = await imu.drain()
    assert len(pkts) > 0, "drain() returned empty after overflow wait"


# ── Runner ────────────────────────────────────────────────────────────────────

async def main():
    print("\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━")
    print(" ICM-42688-P hardware tests")
    print("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━")
    await _run("WHO_AM_I",        test_who_am_i())
    await _run("gravity",         test_gravity())
    await _run("gyro at rest",    test_gyro_at_rest())
    await _run("temperature",     test_temperature())
    await _run("ODR 100 Hz",      test_odr_100())
    await _run("ODR 1000 Hz",     test_odr_1000())
    await _run("accel FS sweep",  test_accel_ranges())
    await _run("gyro FS sweep",   test_gyro_ranges())
    await _run("AAF auto",        test_aaf_auto_low_rate())
    await _run("AAF explicit",    test_aaf_explicit())
    await _run("AAF high-rate",   test_aaf_high_rate())
    await _run("FIFO overflow",   test_fifo_overflow())
    print("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n")


asyncio.run(main())
