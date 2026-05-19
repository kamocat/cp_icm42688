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
ODR_1_5625HZ    = 0b1110
ODR_3_125HZ     = 0b1101
ODR_6_25HZ      = 0b1100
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