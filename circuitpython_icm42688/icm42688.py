"""Async CircuitPython SPI driver for the ICM-42688-P IMU.

Uses abusio (https://github.com/kamocat/CircuitPython_Async_Busio) for
non-blocking DMA transfers. All bus operations are async; call
``await imu.initialize()`` before reading data.

Typical usage::

    import asyncio, board, digitalio, abusio
    from circuitpython_icm42688 import ICM42688_SPI

    cs = digitalio.DigitalInOut(board.GP17)
    cs.direction = digitalio.Direction.OUTPUT
    cs.value = True

    spi = abusio.SPI(board.GP18, board.GP19, board.GP16)  # SCK, MOSI, MISO
    imu = ICM42688_SPI(spi, cs, accel_range=16, gyro_range=2000, odr=100)

    async def main():
        await imu.initialize()
        while True:
            for pkt in await imu.drain():
                print(pkt["accel"], pkt["gyro"], pkt["temperature"])
            await asyncio.sleep(0.01)

    asyncio.run(main())
"""

import asyncio
import math
import struct

from . import registers as R

_G = 9.80665
_RAD_PER_DEG = math.pi / 180.0

_ACCEL_FS_MAP = {
    2:  (R.ACCEL_FS_2G,   2),
    4:  (R.ACCEL_FS_4G,   4),
    8:  (R.ACCEL_FS_8G,   8),
    16: (R.ACCEL_FS_16G, 16),
}

_GYRO_FS_MAP = {
    15.625: (R.GYRO_FS_16DPS,    15.625),
    31.25:  (R.GYRO_FS_31DPS,    31.25),
    62.5:   (R.GYRO_FS_63DPS,    62.5),
    125:    (R.GYRO_FS_125DPS,   125),
    250:    (R.GYRO_FS_250DPS,   250),
    500:    (R.GYRO_FS_500DPS,   500),
    1000:   (R.GYRO_FS_1000DPS, 1000),
    2000:   (R.GYRO_FS_2000DPS, 2000),
}

_ODR_MAP = {
    12.5:   R.ODR_12_5HZ,
    25:     R.ODR_25HZ,
    50:     R.ODR_50HZ,
    100:    R.ODR_100HZ,
    200:    R.ODR_200HZ,
    1000:   R.ODR_1kHZ,
    2000:   R.ODR_2kHZ,
    4000:   R.ODR_4kHZ,
    8000:   R.ODR_8kHZ,
    16000:  R.ODR_16kHZ,
    32000:  R.ODR_32kHZ,
}


def _parse_packet(pkt, accel_scale, gyro_scale):
    """Parse a single 16-byte FIFO packet.

    :param pkt: A 16-byte buffer (bytearray or memoryview).
    :param accel_scale: Pre-computed accelerometer scale (m/s² per LSB).
    :param gyro_scale: Pre-computed gyroscope scale (rad/s per LSB).
    :returns: Dict with keys ``"accel"``, ``"gyro"``, ``"temperature"``,
              ``"timestamp"``, or ``None`` if the header is not a data packet.
    """
    # ICM-42688-P: bit 7 = 1 means non-data message (ODR mismatch, flush);
    # bit 7 = 0 means a normal sensor data packet.
    if pkt[0] & 0x80:
        return None
    # At least one of accel (bit 6) or gyro (bit 5) must be present.
    if not (pkt[0] & 0x60):
        return None

    ax, ay, az = struct.unpack_from(">hhh", pkt, 1)
    gx, gy, gz = struct.unpack_from(">hhh", pkt, 7)

    temp_raw = pkt[13]
    if temp_raw >= 128:
        temp_raw -= 256
    temperature = temp_raw / 2.0 + 25.0

    timestamp = struct.unpack_from("<H", pkt, 14)[0]

    return {
        "accel": (ax * accel_scale, ay * accel_scale, az * accel_scale),
        "gyro":  (gx * gyro_scale,  gy * gyro_scale,  gz * gyro_scale),
        "temperature": temperature,
        "timestamp": timestamp,
    }


class ICM42688_SPI:
    """Async SPI driver for the ICM-42688-P.

    :param spi: An ``abusio.SPI`` instance.
    :param cs: A ``digitalio.DigitalInOut`` configured as output, active-low.
    :param int accel_range: Accelerometer full-scale in g (2, 4, 8, or 16).
    :param gyro_range: Gyroscope full-scale in °/s
        (15.625, 31.25, 62.5, 125, 250, 500, 1000, or 2000).
    :param samplerate: Sample rate in Hz
        (12.5, 25, 50, 100, 200, 1000, 2000, 4000, 8000, 16000, or 32000).
        Note: rates below 12.5 Hz are not supported in accel low-noise mode.
    :param aaf: Anti-alias filter -3 dB cutoff in Hz (40–4000), or ``None`` to
        bypass the filter entirely. The nearest entry in the lookup table is
        used. Defaults to ``None`` (bypass).
    :param int baudrate: SPI clock in Hz; max 24 MHz per datasheet.
    """

    def __init__(self, spi, cs, *, accel_range=2, gyro_range=250, samplerate=1000, aaf=None, baudrate=8_000_000):
        if not hasattr(spi, "write"):
            raise ImportError("abusio.SPI required")
        if accel_range not in _ACCEL_FS_MAP:
            raise ValueError(f"accel_range must be one of {sorted(_ACCEL_FS_MAP)}")
        if gyro_range not in _GYRO_FS_MAP:
            raise ValueError(f"gyro_range must be one of {sorted(_GYRO_FS_MAP)}")
        if samplerate not in _ODR_MAP:
            raise ValueError(f"samplerate must be one of {sorted(_ODR_MAP)}")
        if aaf is not None:
            aaf = R.aaf_for_hz(aaf)
        elif samplerate < 8000:
            aaf = R.aaf_for_hz(samplerate / 2)

        self._spi = spi
        self._cs = cs
        self._baudrate = baudrate

        accel_fs_reg, accel_range_g = _ACCEL_FS_MAP[accel_range]
        gyro_fs_reg, gyro_range_dps = _GYRO_FS_MAP[gyro_range]
        odr_reg = _ODR_MAP[samplerate]

        # FS occupies bits [7:5], ODR bits [3:0]; bit 4 is reserved
        self._accel_config = (accel_fs_reg << 5) | odr_reg
        self._gyro_config  = (gyro_fs_reg  << 5) | odr_reg
        self._accel_scale  = accel_range_g * _G / 32768.0
        self._gyro_scale   = gyro_range_dps * _RAD_PER_DEG / 32768.0
        self._aaf          = aaf

        # Last values from most recent drain()
        self.accel = (0.0, 0.0, 0.0)
        self.gyro  = (0.0, 0.0, 0.0)
        self.temperature = 0.0
        self.timestamp = 0
        self._stall_count = 0


    async def initialize(self):
        """Reset and configure the sensor. Must be awaited before calling drain()."""
        # Soft reset; device takes up to 1 ms (SPI interface also resets)
        await self._write_reg(R.DEVICE_CONFIG, 0x01)
        await asyncio.sleep(0.01)  # 10 ms: safe margin for reset to complete

        # Verify identity
        buf = await self._read_reg(R.WHO_AM_I, 1)
        if buf[0] != R.WHO_AM_I_VALUE:
            raise RuntimeError(
                f"ICM-42688-P not found (WHO_AM_I=0x{buf[0]:02X}, expected 0x{R.WHO_AM_I_VALUE:02X})"
            )

        # Enable accel + gyro in low-noise mode
        await self._write_reg(R.PWR_MGMT0, R.GYRO_LN_MODE | R.ACCEL_LN_MODE)
        await asyncio.sleep(0.001)  # wait for LN mode to settle

        # Set full-scale range and ODR
        await self._write_reg(R.ACCEL_CONFIG0, self._accel_config)
        await self._write_reg(R.GYRO_CONFIG0,  self._gyro_config)

        # Enable FIFO in stop-on-full mode with FIFO_RESUME_PARTIAL_RD set (bit 6
        # of FIFO_CONFIG1 = 0x40).  STOP mode (FIFO_CONFIG bits[7:6]=0b10) prevents
        # overflow when the host is delayed by SD writes; the FIFO simply pauses
        # at ~2064 bytes until drain() empties it.  FIFO_RESUME_PARTIAL_RD allows
        # drain() to read an arbitrary number of complete packets in one call and
        # have the FIFO counter remain accurate — without it, reading fewer bytes
        # than are currently in the FIFO stalls the counter (returns 0xFF).
        await self._write_reg(R.FIFO_CONFIG,  R.FIFO_MODE_STOP)
        await self._write_reg(
            R.FIFO_CONFIG1,
            R.FIFO_ACCEL_EN | R.FIFO_GYRO_EN | R.FIFO_TEMP_EN | R.FIFO_TMST_EN
            | R.FIFO_RESUME_PARTIAL_RD,
        )
        # Readback to verify registers were written and sensors are running.
        # Expected: PWR=0f FIFO_CFG=80 FIFO_CFG1=4f ACC=66 GYRO=66
        pwr_rb   = await self._read_reg(R.PWR_MGMT0, 1)
        fc_rb    = await self._read_reg(R.FIFO_CONFIG, 1)
        fc1_rb   = await self._read_reg(R.FIFO_CONFIG1, 1)
        acc_rb   = await self._read_reg(R.ACCEL_CONFIG0, 1)
        gyro_rb  = await self._read_reg(R.GYRO_CONFIG0, 1)
        print(f"INIT: PWR={pwr_rb[0]:02x} FIFO_CFG={fc_rb[0]:02x} "
              f"FIFO_CFG1={fc1_rb[0]:02x} ACC={acc_rb[0]:02x} GYRO={gyro_rb[0]:02x}")

        # Configure accel AAF via MREG1 (accel AAF lives in MREG1, not Bank 1)
        if self._aaf is None:
            await self._write_mreg1(R.ACCEL_CONFIG_STATIC2, 0x01)  # ACCEL_AAF_DIS
        else:
            delt, deltsqr, bitshift = self._aaf
            await self._write_mreg1(R.ACCEL_CONFIG_STATIC2, (delt << 2) & 0xFC)
            await self._write_mreg1(R.ACCEL_CONFIG_STATIC3, deltsqr & 0xFF)
            await self._write_mreg1(R.ACCEL_CONFIG_STATIC4, (bitshift << 4) | ((deltsqr >> 8) & 0x0F))

        # Configure gyro AAF via Bank 1 (gyro AAF is in regular Bank 1)
        await self._set_bank(1)
        if self._aaf is None:
            await self._write_reg(R.GYRO_CONFIG_STATIC2, 0x01)  # GYRO_AAF_DIS
        else:
            delt, deltsqr, bitshift = self._aaf
            await self._write_reg(R.GYRO_CONFIG_STATIC3, delt & 0x3F)
            await self._write_reg(R.GYRO_CONFIG_STATIC4, deltsqr & 0xFF)
            await self._write_reg(R.GYRO_CONFIG_STATIC5, (bitshift << 4) | ((deltsqr >> 8) & 0x0F))
            await self._write_reg(R.GYRO_CONFIG_STATIC2, 0x00)  # AAF + NF both enabled
        await self._set_bank(0)

    async def drain(self):
        """Read and return all complete packets currently in the FIFO.

        :returns: List of dicts, each with keys ``"accel"`` (x,y,z) m/s²,
                  ``"gyro"`` (x,y,z) rad/s, and ``"temperature"`` °C.
                  Empty list if the FIFO has no complete packets yet.

        Also updates ``self.accel``, ``self.gyro``, ``self.temperature`` with
        the values from the last (most recent) packet.

        Reads exactly the number of complete 16-byte packets present at the time
        of the FIFO_COUNT read.  FIFO_RESUME_PARTIAL_RD (set in initialize) allows
        this without stalling the FIFO counter even though new packets may have
        arrived by the time the data SPI transaction completes.
        """
        count_raw = await self._read_reg(R.FIFO_COUNTH, 2)
        fifo_bytes = ((count_raw[0] & 0x1F) << 8) | count_raw[1]

        # Any count above the physical 4096-byte FIFO capacity is impossible and
        # indicates SPI corruption (MISO stuck high → 0xFF bytes, giving counts
        # like 7936 or 8191).  Do NOT issue a FIFO_DATA read in this state: the
        # dummy SPI clocks would advance the FIFO read pointer and silently
        # discard valid data still accumulating inside the chip.  Back off and
        # let the chip self-recover; after ~300ms of persistent stall issue a
        # soft-reset re-initialization to force recovery.
        if fifo_bytes > 4096:
            self._stall_count += 1
            # After ~300ms of persistent stall (~20 drain calls at ~66/s
            # when stalling), attempt a soft-reset re-initialization.
            # Exceptions are swallowed so drain() never raises; the chip
            # may still be unresponsive and we will retry next cycle.
            if self._stall_count >= 20:
                self._stall_count = 0
                try:
                    await self.initialize()
                except Exception:
                    pass
            return []
        self._stall_count = 0

        num_packets = fifo_bytes // R.FIFO_PACKET_SIZE
        if num_packets == 0:
            return []

        raw = await self._read_reg(R.FIFO_DATA, num_packets * R.FIFO_PACKET_SIZE)

        packets = []
        for i in range(num_packets):
            pkt = raw[i * R.FIFO_PACKET_SIZE : (i + 1) * R.FIFO_PACKET_SIZE]
            result = _parse_packet(pkt, self._accel_scale, self._gyro_scale)
            if result is not None:
                packets.append(result)

        if packets:
            last = packets[-1]
            self.accel = last["accel"]
            self.gyro  = last["gyro"]
            self.temperature = last["temperature"]
            self.timestamp = last["timestamp"]

        return packets

    # ── Low-level SPI helpers ────────────────────────────────────────────────

    async def _set_bank(self, bank):
        """Switch register bank (0–3). Always restore to bank 0 after Bank 1+ access."""
        await self._write_reg(R.BANK_SEL, bank & 0x07)

    async def _write_mreg1(self, addr, val):
        """Write one byte to MREG1 (method-register bank 1, Bank 0 context).

        MREG1 contains the accel AAF registers and other advanced config.
        The write sequence is: select MREG1 via BLK_SEL_W, set address in
        MADDR_W, write data to M_W, then wait 10 µs.
        All three registers are in Bank 0.
        """
        await self._write_reg(R.BLK_SEL_W, 0x00)   # open MREG1
        await self._write_reg(R.MADDR_W,   addr)    # set address
        await self._write_reg(R.M_W,       val)     # write data
        await asyncio.sleep(0.000010)               # 10 µs settling time
        await self._write_reg(R.BLK_SEL_W, 0x00)   # close MREG access

    async def _write_reg(self, reg, val):
        """Write a single byte to a register."""
        while not self._spi.try_lock():
            await asyncio.sleep(0)
        self._spi.configure(baudrate=self._baudrate, polarity=0, phase=0)
        self._cs.value = False
        buf = bytearray([reg & 0x7F, val])
        await self._spi.write(buf)
        self._cs.value = True
        self._spi.unlock()

    async def _read_reg(self, reg, n):
        """Read n bytes starting at reg. Returns a bytearray of length n."""
        cmd = bytearray(n + 1)
        buf = bytearray(n + 1)
        cmd[0] = reg | 0x80
        while not self._spi.try_lock():
            await asyncio.sleep(0)
        self._spi.configure(baudrate=self._baudrate, polarity=0, phase=0)
        self._cs.value = False
        await self._spi.write_readinto(cmd, buf)
        self._cs.value = True
        self._spi.unlock()
        return buf[1:]
