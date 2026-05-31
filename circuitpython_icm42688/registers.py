# ICM-42688-P register addresses and constants (Bank 0)

# Identity
WHO_AM_I        = 0x75
WHO_AM_I_VALUE  = 0x47

# Configuration
DEVICE_CONFIG   = 0x11  # bit 0: soft reset
PWR_MGMT0       = 0x4E  # bits [3:2]: gyro mode, bits [1:0]: accel mode
GYRO_CONFIG0    = 0x4F  # bits [7:4]: FS, bits [3:0]: ODR
ACCEL_CONFIG0   = 0x50  # bits [7:4]: FS, bits [3:0]: ODR

# FIFO
FIFO_CONFIG     = 0x16  # bits [7:6]: FIFO_MODE
FIFO_CONFIG1    = 0x5F  # enable flags
FIFO_COUNTH     = 0x2E  # bits [3:0]: upper 4 bits of 12-bit byte count
FIFO_COUNTL     = 0x2F  # lower 8 bits
FIFO_DATA       = 0x30  # burst-read output register

# Interrupt status
INT_STATUS      = 0x2D  # bit 2: FIFO_THS, bit 1: FIFO_FULL, bit 0: DATA_RDY

# Bank select
BANK_SEL        = 0x76

# ── MREG1 access registers (Bank 0) ─────────────────────────────────────────
# ACCEL AAF and other advanced registers live in MREG1 (not regular Bank 1).
# Write sequence: BLK_SEL_W←0x00, MADDR_W←addr, M_W←data, wait 10µs
BLK_SEL_W       = 0x79  # bits [1:0]: MREG bank select for write (0=MREG1)
MADDR_W         = 0x7A  # MREG start address for write
M_W             = 0x7B  # MREG write data (auto-increments address each write)

# ── MREG1 address space: Accel anti-alias filter ─────────────────────────────
# Accel AAF registers are in MREG1 (not Bank 1!) at these addresses:
ACCEL_CONFIG_STATIC2 = 0x03  # MREG1: bits [7:2]: ACCEL_AAF_DELT, bit [0]: ACCEL_AAF_DIS
ACCEL_CONFIG_STATIC3 = 0x04  # MREG1: ACCEL_AAF_DELTSQR[7:0]
ACCEL_CONFIG_STATIC4 = 0x05  # MREG1: bits [7:4]: ACCEL_AAF_BITSHIFT, bits [3:0]: ACCEL_AAF_DELTSQR[11:8]

# ── Bank 1: Gyro anti-alias filter (accessible via BANK_SEL) ─────────────────
# Gyro (Bank 1)
GYRO_CONFIG_STATIC2  = 0x0B  # bit [1]: GYRO_NF_DIS, bit [0]: GYRO_AAF_DIS
GYRO_CONFIG_STATIC3  = 0x0C  # bits [5:0]: GYRO_AAF_DELT
GYRO_CONFIG_STATIC4  = 0x0D  # GYRO_AAF_DELTSQR[7:0]
GYRO_CONFIG_STATIC5  = 0x0E  # bits [7:4]: GYRO_AAF_BITSHIFT, bits [3:0]: GYRO_AAF_DELTSQR[11:8]

# ── AAF lookup table: (3dB_bandwidth_hz, delt, deltsqr, bitshift) ──────────
# Full table from the ICM-42688-P application note (AN-000364).
# Use aaf_for_hz() to select the nearest entry by -3 dB frequency.
_AAF_TABLE = (
    (  42,  1,    1, 15),
    (  84,  2,    4, 13),
    ( 126,  3,    9, 12),
    ( 170,  4,   16, 11),
    ( 213,  5,   25, 10),
    ( 258,  6,   36, 10),
    ( 303,  7,   49,  9),
    ( 348,  8,   64,  9),
    ( 394,  9,   81,  9),
    ( 441, 10,  100,  8),
    ( 488, 11,  122,  8),
    ( 536, 12,  144,  8),
    ( 585, 13,  170,  8),
    ( 634, 14,  196,  7),
    ( 684, 15,  224,  7),
    ( 734, 16,  256,  7),
    ( 785, 17,  288,  7),
    ( 837, 18,  324,  7),
    ( 890, 19,  360,  6),
    ( 943, 20,  400,  6),
    ( 997, 21,  440,  6),
    (1051, 22,  488,  6),
    (1107, 23,  528,  6),
    (1163, 24,  576,  6),
    (1220, 25,  624,  6),
    (1277, 26,  680,  6),
    (1336, 27,  736,  5),
    (1395, 28,  784,  5),
    (1454, 29,  848,  5),
    (1515, 30,  896,  5),
    (1577, 31,  960,  5),
    (1639, 32, 1024,  5),
    (1702, 33, 1088,  5),
    (1766, 34, 1152,  5),
    (1830, 35, 1232,  5),
    (1896, 36, 1296,  5),
    (1962, 37, 1376,  4),
    (2029, 38, 1440,  4),
    (2097, 39, 1536,  4),
    (2166, 40, 1600,  4),
    (2235, 41, 1696,  4),
    (2306, 42, 1760,  4),
    (2377, 43, 1856,  4),
    (2449, 44, 1952,  4),
    (2522, 45, 2016,  4),
    (2596, 46, 2112,  4),
    (2671, 47, 2208,  4),
    (2746, 48, 2304,  4),
    (2823, 49, 2400,  4),
    (2900, 50, 2496,  4),
    (2978, 51, 2592,  4),
    (3057, 52, 2720,  4),
    (3137, 53, 2816,  3),
    (3217, 54, 2944,  3),
    (3299, 55, 3008,  3),
    (3381, 56, 3136,  3),
    (3464, 57, 3264,  3),
    (3548, 58, 3392,  3),
    (3633, 59, 3456,  3),
    (3718, 60, 3584,  3),
    (3805, 61, 3712,  3),
    (3892, 62, 3840,  3),
    (3979, 63, 3968,  3),
)


def aaf_for_hz(hz):
    """Return ``(delt, deltsqr, bitshift)`` for the nearest available -3 dB
    corner frequency.

    :param hz: Desired -3 dB cutoff in Hz.
    :raises ValueError: if ``hz`` is below 40 or above 4000.
    """
    if hz < 40 or hz > 4000:
        raise ValueError(f"AAF frequency must be 40–4000 Hz, got {hz}")
    row = min(_AAF_TABLE, key=lambda r: abs(r[0] - hz))
    return row[1], row[2], row[3]

# ── PWR_MGMT0 mode bits ──────────────────────────────────────────────────────
GYRO_LN_MODE    = 0x0C  # bits [3:2] = 0b11 (low-noise)
ACCEL_LN_MODE   = 0x03  # bits [1:0] = 0b11 (low-noise)

# ── FIFO_CONFIG bits [7:6] ───────────────────────────────────────────────────
FIFO_MODE_BYPASS = 0x00
FIFO_MODE_STREAM = 0x40  # stream-to-FIFO (newest data kept on overflow)
FIFO_MODE_STOP   = 0x80  # stop-on-full

# ── FIFO_CONFIG1 enable bits ─────────────────────────────────────────────────
FIFO_ACCEL_EN   = 0x01
FIFO_GYRO_EN    = 0x02
FIFO_TEMP_EN    = 0x04
FIFO_TMST_EN    = 0x08  # include 2-byte timestamp → 16-byte packets
FIFO_RESUME_PARTIAL_RD = 0x40  # bit 6: allow partial FIFO reads without stalling the counter

# Packet size when ACCEL + GYRO + TEMP + TMST are all enabled:
# 1 (header) + 6 (accel) + 6 (gyro) + 1 (temp) + 2 (timestamp) = 16 bytes
FIFO_PACKET_SIZE = 16

# ── Accel full-scale (bits [7:4] of ACCEL_CONFIG0) ──────────────────────────
ACCEL_FS_2G     = 0b011   # ±2 g   → 16384 LSB/g
ACCEL_FS_4G     = 0b010   # ±4 g   → 8192 LSB/g
ACCEL_FS_8G     = 0b001   # ±8 g   → 4096 LSB/g
ACCEL_FS_16G    = 0b000   # ±16 g  → 2048 LSB/g

# ── Gyro full-scale (bits [7:4] of GYRO_CONFIG0) ────────────────────────────
GYRO_FS_16DPS   = 0b111   # ±15.625   °/s → 13107 LSB/°/s
GYRO_FS_31DPS   = 0b110   # ±31.25
GYRO_FS_63DPS   = 0b101   # ±62.5
GYRO_FS_125DPS  = 0b100   # ±125  °/s → 2621  LSB/°/s
GYRO_FS_250DPS  = 0b011   # ±250  °/s → 131   LSB/°/s
GYRO_FS_500DPS  = 0b010   # ±500  °/s → 65.5  LSB/°/s
GYRO_FS_1000DPS = 0b001   # ±1000 °/s → 32.8  LSB/°/s
GYRO_FS_2000DPS = 0b000   # ±2000 °/s → 16.4  LSB/°/s

# ── ODR (bits [3:0] of ACCEL_CONFIG0 / GYRO_CONFIG0) ────────────────────────
ODR_12_5HZ      = 0b1011
ODR_25HZ        = 0b1010
ODR_50HZ        = 0b1001
ODR_100HZ       = 0b1000
ODR_200HZ       = 0b0111
ODR_1kHZ        = 0b0110
ODR_2kHZ        = 0b0101
ODR_4kHZ        = 0b0100
ODR_8kHZ        = 0b0011
ODR_16kHZ       = 0b0010
ODR_32kHZ       = 0b0001