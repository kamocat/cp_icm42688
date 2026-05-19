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

# Packet size when ACCEL + GYRO + TEMP + TMST are all enabled:
# 1 (header) + 6 (accel) + 6 (gyro) + 1 (temp) + 2 (timestamp) = 16 bytes
FIFO_PACKET_SIZE = 16

# ── Accel full-scale (bits [7:4] of ACCEL_CONFIG0) ──────────────────────────
ACCEL_FS_2G     = 0x00   # ±2 g   → 16384 LSB/g
ACCEL_FS_4G     = 0x10   # ±4 g   → 8192 LSB/g
ACCEL_FS_8G     = 0x20   # ±8 g   → 4096 LSB/g
ACCEL_FS_16G    = 0x30   # ±16 g  → 2048 LSB/g

# ── Gyro full-scale (bits [7:4] of GYRO_CONFIG0) ────────────────────────────
GYRO_FS_250DPS  = 0x00   # ±250  °/s → 131   LSB/°/s
GYRO_FS_500DPS  = 0x10   # ±500  °/s → 65.5  LSB/°/s
GYRO_FS_1000DPS = 0x20   # ±1000 °/s → 32.8  LSB/°/s
GYRO_FS_2000DPS = 0x30   # ±2000 °/s → 16.4  LSB/°/s

# ── ODR (bits [3:0] of ACCEL_CONFIG0 / GYRO_CONFIG0) ────────────────────────
ODR_1_5625HZ    = 0x00
ODR_3_125HZ     = 0x01
ODR_6_25HZ      = 0x02
ODR_12_5HZ      = 0x03
ODR_25HZ        = 0x04
ODR_50HZ        = 0x05
ODR_100HZ       = 0x06
ODR_200HZ       = 0x07
ODR_400HZ       = 0x08
ODR_800HZ       = 0x09
ODR_1600HZ      = 0x0A
