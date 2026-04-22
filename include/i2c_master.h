#ifndef I2C_MASTER_H
#define I2C_MASTER_H

#include <stdint.h>
#include <stdbool.h>

/* =========================================================
 * i2c_master.h — I2C master driver without any library
 * Direct register manipulation on ESP32 (Xtensa LX6)
 * Based on ESP32 Technical Reference Manual section 11
 * ========================================================= */

/* --- I2C peripheral base addresses ---
 * Two I2C controllers available on ESP32: I2C0 and I2C1
 * We use I2C0 by default (GPIO21=SDA, GPIO22=SCL) */
#define I2C0_BASE_ADDR   0x3FF53000
#define I2C1_BASE_ADDR   0x3FF67000

/* --- Register offsets from base address ---
 * Every register is 32 bits wide, aligned on 4 bytes
 * Names come directly from the TRM (Technical Reference Manual) */
#define I2C_SCL_LOW_PERIOD_REG    0x00  /* SCL low level period */
#define I2C_CTR_REG               0x04  /* Control register */
#define I2C_SR_REG                0x08  /* Status register */
#define I2C_TO_REG                0x0C  /* Timeout register */
#define I2C_SLAVE_ADDR_REG        0x10  /* Slave address (used in slave mode) */
#define I2C_RXFIFO_ST_REG         0x14  /* RX FIFO status */
#define I2C_FIFO_CONF_REG         0x18  /* FIFO configuration (bit11=tx_rst, bit12=rx_rst) */
#define I2C_FIFO_DATA_REG         0x1C  /* FIFO data port */
#define I2C_INT_RAW_REG           0x20  /* Interrupt raw status */
#define I2C_INT_CLR_REG           0x24  /* Interrupt clear */
#define I2C_INT_ENA_REG           0x28  /* Interrupt enable */
#define I2C_INT_STATUS_REG        0x2C  /* Interrupt masked status */
#define I2C_SDA_HOLD_REG          0x30  /* SDA hold time after SCL falling edge */
#define I2C_SDA_SAMPLE_REG        0x34  /* SDA sample time after SCL rising edge */
#define I2C_SCL_HIGH_PERIOD_REG   0x38  /* SCL high level period */
#define I2C_SCL_START_HOLD_REG    0x40  /* START condition hold time */
#define I2C_SCL_RSTART_SETUP_REG  0x44  /* REPEATED START setup time */
#define I2C_SCL_STOP_HOLD_REG     0x48  /* STOP condition hold time */
#define I2C_SCL_STOP_SETUP_REG    0x4C  /* STOP condition setup time */
#define I2C_SCL_FILTER_CFG_REG    0x50  /* SCL digital filter config */
#define I2C_SDA_FILTER_CFG_REG    0x54  /* SDA digital filter config */
/* CMD registers: 16 command slots, each 32 bits */
#define I2C_COMD0_REG             0x58  /* Command 0 */
/* Commands 1-15 follow at +4 each: 0x5C, 0x60 ... 0x94 */

/* --- I2C_CTR_REG bit fields ---
 * Each bit controls a specific hardware behavior */
#define I2C_CTR_SDA_FORCE_OUT     (1 << 0)  /* SDA output enable (must be 1 in master mode) */
#define I2C_CTR_SCL_FORCE_OUT     (1 << 1)  /* SCL output enable (must be 1 in master mode) */
#define I2C_CTR_SAMPLE_SCL_LEVEL  (1 << 2)  /* Sample SDA on SCL high (normal I2C = 0) */
#define I2C_CTR_MS_MODE           (1 << 4)  /* 1 = master, 0 = slave */
#define I2C_CTR_TRANS_START       (1 << 5)  /* Write 1 to start a transaction */
#define I2C_CTR_TX_LSB_FIRST      (1 << 6)  /* Bit order: 1 = LSB first, 0 = MSB first */
#define I2C_CTR_RX_LSB_FIRST      (1 << 7)  /* Same for receive direction */
#define I2C_CTR_CLK_EN            (1 << 8)  /* Register clock enable */

/* --- I2C_SR_REG bit fields (status, read-only) --- */
#define I2C_SR_ACK_REC            (1 << 0)   /* Last ACK received (0 = ACK, 1 = NACK) */
#define I2C_SR_SLAVE_RW           (1 << 1)   /* Direction seen in slave mode */
#define I2C_SR_TIME_OUT           (1 << 2)   /* Timeout has occurred on bus */
#define I2C_SR_ARB_LOST           (1 << 3)   /* Arbitration lost (multi-master) */
#define I2C_SR_BUS_BUSY           (1 << 4)   /* Bus is currently active */
#define I2C_SR_SLAVE_ADDRESSED    (1 << 5)   /* Our slave address was matched */
#define I2C_SR_BYTE_TRANS         (1 << 6)   /* One byte has been transmitted */
#define I2C_SR_RXFIFO_CNT_SHIFT   8
#define I2C_SR_RXFIFO_CNT_MASK    (0x3F << 8)   /* Number of bytes in RX FIFO */
#define I2C_SR_TXFIFO_CNT_SHIFT   18
#define I2C_SR_TXFIFO_CNT_MASK    (0x3F << 18)  /* Number of bytes in TX FIFO */

/* --- I2C command opcodes ---
 * Each CMD register encodes one I2C operation
 * Format: [13:11]=opcode [10]=ack_en [9]=ack_exp [8]=ack_val [7:0]=byte_num */
#define I2C_CMD_RSTART  0  /* Generate (repeated) START condition */
#define I2C_CMD_WRITE   1  /* Write bytes from FIFO to bus */
#define I2C_CMD_READ    2  /* Read bytes from bus into FIFO */
#define I2C_CMD_STOP    3  /* Generate STOP condition */
#define I2C_CMD_END     4  /* End of command list (used for multi-transaction) */

/* Helper macro to build a CMD register value */
#define I2C_CMD(op, byte_num, ack_en, ack_exp, ack_val) \
    (((uint32_t)(op) << 11) | \
     ((uint32_t)(ack_en) << 10) | \
     ((uint32_t)(ack_exp) << 9) | \
     ((uint32_t)(ack_val) << 8) | \
     ((uint32_t)(byte_num) & 0xFF))

/* --- Interrupt bits in INT_RAW / INT_CLR / INT_ENA --- */
#define I2C_INT_RX_RECV_FULL     (1 << 0)
#define I2C_INT_TX_SEND_EMPTY    (1 << 1)
#define I2C_INT_RX_WATER_MARK    (1 << 2)
#define I2C_INT_TX_WATER_MARK    (1 << 3)
#define I2C_INT_DETECT_START     (1 << 4)
#define I2C_INT_TIME_OUT         (1 << 5)
#define I2C_INT_TRANS_COMPLETE   (1 << 6)  /* Transaction finished */
#define I2C_INT_MASTER_TRAN_COMP (1 << 7)
#define I2C_INT_ARBITRATION_LOST (1 << 8)
#define I2C_INT_SLAVE_TRAN_COMP  (1 << 9)
#define I2C_INT_ACK_ERR          (1 << 10) /* NACK received where ACK was expected */
#define I2C_INT_RX_REC_FULL      (1 << 11)
#define I2C_INT_TX_SEND_EMPTY2   (1 << 12)

/* --- I2C bus frequencies ---
 * Timings are calculated for a 80 MHz APB clock
 * See Phase 1 init comments for the full math */
#define I2C_FREQ_STANDARD   100000   /* 100 kHz — standard mode */
#define I2C_FREQ_FAST       400000   /* 400 kHz — fast mode */

/* --- APB (Advanced Peripheral Bus) clock ---
 * The I2C timing registers count in APB clock cycles
 * By default the ESP32 runs APB at 80 MHz */
#define APB_CLK_FREQ        80000000

/* --- I2C error codes --- */
typedef enum {
    I2C_OK          =  0,
    I2C_ERR_TIMEOUT = -1,  /* Bus stuck, device not responding fast enough */
    I2C_ERR_NACK    = -2,  /* Device did not acknowledge — wrong address or busy */
    I2C_ERR_ARB     = -3,  /* Arbitration lost on multi-master bus */
    I2C_ERR_BUS     = -4   /* Generic bus error */
} i2c_err_t;

/* --- GPIO & peripheral reset registers ---
 * Needed to enable the I2C peripheral clock and configure GPIO pads */
#define DPORT_PERIP_CLK_EN_REG    0x3FF000C0  /* Peripheral clock enable */
#define DPORT_PERIP_RST_EN_REG    0x3FF000C4  /* Peripheral reset enable */
#define DPORT_I2C_EXT0_CLK_EN    (1 << 7)
#define DPORT_I2C_EXT1_CLK_EN    (1 << 8)
#define DPORT_I2C_EXT0_RST_EN    (1 << 7)
#define DPORT_I2C_EXT1_RST_EN    (1 << 8)

/* GPIO pin function select registers */
#define GPIO_BASE_ADDR            0x3FF44000
#define GPIO_FUNC_IN_SEL_CFG_REG  0x3FF44130  /* For matrix input signal routing */
#define IO_MUX_BASE               0x3FF49000
/* Each GPIO has its own config register at IO_MUX_BASE + gpio_num * 4 */

/* IOMUX function number for I2C on GPIO21/22 (default pins) */
#define PIN_FUNC_GPIO             2   /* Route pin through GPIO matrix */

/* =========================================================
 * Public API
 * ========================================================= */

/*
 * i2c_init — initialize the I2C master peripheral
 * port     : 0 or 1 (two I2C controllers available)
 * sda_pin  : GPIO number for SDA line
 * scl_pin  : GPIO number for SCL line
 * freq_hz  : bus frequency in Hz (use I2C_FREQ_STANDARD or I2C_FREQ_FAST)
 */
i2c_err_t i2c_init(int port, int sda_pin, int scl_pin, uint32_t freq_hz);

/*
 * i2c_write — send bytes to a slave device
 * addr      : 7-bit I2C slave address (NOT shifted, we add the R/W bit)
 * data      : pointer to bytes to send
 * len       : number of bytes to send
 * stop      : if true, send STOP after last byte
 */
i2c_err_t i2c_write(int port, uint8_t addr, const uint8_t *data, size_t len, bool stop);

/*
 * i2c_read — receive bytes from a slave device
 * addr      : 7-bit I2C slave address
 * data      : buffer to store received bytes
 * len       : number of bytes to read
 */
i2c_err_t i2c_read(int port, uint8_t addr, uint8_t *data, size_t len);

/*
 * i2c_write_reg — convenience: write a value to a specific register of a slave
 * Very common pattern: send reg_addr then data_byte in one transaction
 */
i2c_err_t i2c_write_reg(int port, uint8_t addr, uint8_t reg, uint8_t value);

#endif /* I2C_MASTER_H */
