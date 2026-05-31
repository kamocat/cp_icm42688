"""Host-side unit tests for circuitpython_icm42688.

No hardware or mock SPI required. Covers:
  - Constructor validation
  - registers.aaf_for_hz (pure function)
  - Auto-AAF selection logic
  - _parse_packet (pure FIFO packet parser)

Run with:
    cd /home/marshal/Documents/cp_icm42688
    python -m pytest tests/test_unit.py -v
"""

import math
import struct
from types import SimpleNamespace

import pytest

from circuitpython_icm42688.icm42688 import ICM42688_SPI, _parse_packet
from circuitpython_icm42688 import registers as R

_G = 9.80665
_RAD_PER_DEG = math.pi / 180.0

# Minimal stubs — constructor only checks hasattr(spi, "write") and stores both
_spi = lambda: SimpleNamespace(write=True)
_cs  = lambda: SimpleNamespace(value=True)


# ── 1.1 Constructor validation ────────────────────────────────────────────────

def test_valid_defaults():
    ICM42688_SPI(_spi(), _cs())


@pytest.mark.parametrize("bad", [3, 5, 6, 7, 32, -1])
def test_bad_accel_range(bad):
    with pytest.raises(ValueError):
        ICM42688_SPI(_spi(), _cs(), accel_range=bad)


@pytest.mark.parametrize("bad", [1, 0.5, 3000])
def test_bad_gyro_range(bad):
    with pytest.raises(ValueError):
        ICM42688_SPI(_spi(), _cs(), gyro_range=bad)


@pytest.mark.parametrize("bad", [0, 300, 999])
def test_bad_samplerate(bad):
    with pytest.raises(ValueError):
        ICM42688_SPI(_spi(), _cs(), samplerate=bad)


def test_aaf_arg_too_low():
    with pytest.raises(ValueError):
        ICM42688_SPI(_spi(), _cs(), aaf=39)


def test_aaf_arg_too_high():
    with pytest.raises(ValueError):
        ICM42688_SPI(_spi(), _cs(), aaf=4001)


def test_bad_spi_no_write():
    with pytest.raises(ImportError):
        ICM42688_SPI(SimpleNamespace(), _cs())


# ── 1.2 registers.aaf_for_hz ──────────────────────────────────────────────────

@pytest.mark.parametrize("hz,expected", [
    (42,   (1,    1, 15)),
    (997,  (21, 440,  6)),
    (3979, (63, 3968,  3)),
])
def test_aaf_exact_entries(hz, expected):
    assert R.aaf_for_hz(hz) == expected


def test_aaf_nearest_entry():
    # 1000 Hz sits between table entries 997 and 1051; 997 is closer (diff=3 vs 51)
    assert R.aaf_for_hz(1000) == R.aaf_for_hz(997)


@pytest.mark.parametrize("hz", [39, 4001])
def test_aaf_out_of_range(hz):
    with pytest.raises(ValueError):
        R.aaf_for_hz(hz)


# ── 1.3 Auto-AAF logic in constructor ────────────────────────────────────────

def test_auto_aaf_bypassed_at_high_rate():
    # samplerate >= 8000 with aaf=None → _aaf stays None
    imu = ICM42688_SPI(_spi(), _cs(), samplerate=8000, aaf=None)
    assert imu._aaf is None


def test_auto_aaf_set_at_low_rate():
    # samplerate=100, aaf=None → _aaf = aaf_for_hz(50) = ODR/2
    imu = ICM42688_SPI(_spi(), _cs(), samplerate=100, aaf=None)
    assert imu._aaf == R.aaf_for_hz(50)


def test_explicit_aaf_stored():
    imu = ICM42688_SPI(_spi(), _cs(), samplerate=1000, aaf=500)
    assert imu._aaf == R.aaf_for_hz(500)


# ── 1.4 _parse_packet ────────────────────────────────────────────────────────

_ACCEL_SCALE_2G  = 2 * _G / 32768.0
_GYRO_SCALE_250  = 250 * _RAD_PER_DEG / 32768.0


def _make_packet(header=0x60, ax=0, ay=0, az=0, gx=0, gy=0, gz=0, temp=0, timestamp=0):
    """Build a synthetic 16-byte FIFO packet."""
    pkt = bytearray(16)
    pkt[0] = header
    struct.pack_into(">hhh", pkt, 1, ax, ay, az)
    struct.pack_into(">hhh", pkt, 7, gx, gy, gz)
    pkt[13] = temp & 0xFF
    struct.pack_into("<H", pkt, 14, timestamp)
    return pkt


def test_parse_invalid_header():
    # header=0x80: MSG bit set (ODR change / flush event) → not a sensor data packet
    assert _parse_packet(_make_packet(header=0x80), _ACCEL_SCALE_2G, _GYRO_SCALE_250) is None
    # header=0x00: neither accel nor gyro bits set → also not a valid data packet
    assert _parse_packet(_make_packet(header=0x00), _ACCEL_SCALE_2G, _GYRO_SCALE_250) is None


def test_parse_gravity_z():
    # az=16384 raw with 2g range → 16384 * 2g/32768 = 9.80665 m/s²
    result = _parse_packet(_make_packet(az=16384), _ACCEL_SCALE_2G, _GYRO_SCALE_250)
    assert result is not None
    ax, ay, az = result["accel"]
    assert ax == pytest.approx(0.0)
    assert ay == pytest.approx(0.0)
    assert az == pytest.approx(_G)


def test_parse_gyro_zero():
    result = _parse_packet(_make_packet(), _ACCEL_SCALE_2G, _GYRO_SCALE_250)
    assert result["gyro"] == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("raw_byte,expected_c", [
    (0,   25.0),
    (50,  50.0),
    (127, 88.5),
    (128, -39.0),   # signed underflow: 128-256=-128; -128/2+25
    (255, 24.5),    # 255-256=-1; -1/2+25
])
def test_parse_temperature(raw_byte, expected_c):
    result = _parse_packet(_make_packet(temp=raw_byte), _ACCEL_SCALE_2G, _GYRO_SCALE_250)
    assert result["temperature"] == pytest.approx(expected_c)


def test_parse_timestamp():
    # LE bytes 0x34, 0x12 → 0x1234 = 4660
    result = _parse_packet(_make_packet(timestamp=0x1234), _ACCEL_SCALE_2G, _GYRO_SCALE_250)
    assert result["timestamp"] == 0x1234


def test_parse_two_valid_packets():
    p1 = _make_packet(az=16384, temp=0,  timestamp=100)
    p2 = _make_packet(az=0,     temp=50, timestamp=200)
    raw = p1 + p2
    results = [
        _parse_packet(raw[i*16:(i+1)*16], _ACCEL_SCALE_2G, _GYRO_SCALE_250)
        for i in range(2)
    ]
    assert results[0] is not None
    assert results[1] is not None
    assert results[0]["accel"][2] == pytest.approx(_G)
    assert results[1]["temperature"] == pytest.approx(50.0)
    assert results[0]["timestamp"] == 100
    assert results[1]["timestamp"] == 200


def test_parse_mixed_valid_invalid():
    packets = [
        _make_packet(header=0x60, az=16384),   # valid: accel+gyro data packet
        _make_packet(header=0x80),              # invalid: MSG bit set
        _make_packet(header=0x60, az=0),        # valid: accel+gyro data packet
    ]
    raw = b"".join(packets)
    results = [
        _parse_packet(raw[i*16:(i+1)*16], _ACCEL_SCALE_2G, _GYRO_SCALE_250)
        for i in range(3)
    ]
    valid = [r for r in results if r is not None]
    assert len(valid) == 2
    assert results[1] is None
