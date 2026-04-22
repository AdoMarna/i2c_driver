/* =========================================================
 * i2c_master.c — I2C master driver, zero external library
 *
 * We talk directly to the ESP32 I2C controller hardware
 * by reading and writing memory-mapped registers.
 *
 * The ESP32 I2C controller uses a "command list" approach:
 * you fill registers I2C_COMD0..15 with a sequence of
 * operations (START, WRITE, READ, STOP), load data into the
 * TX FIFO, then fire the transaction and wait for completion.
 *
 * Reference: ESP32 Technical Reference Manual
 *            Chapter 11 — I2C Controller
 * ========================================================= */

#include "i2c_master.h"
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "rom/gpio.h"          /* gpio_matrix_out / gpio_matrix_in (ROM functions, all IDF versions) */
#include "soc/gpio_sig_map.h"  /* I2CEXT0_SCL_IN_IDX and friends */

static const char *TAG = "i2c_master";

/* =========================================================
 * Low-level register access helpers
 *
 * On the ESP32, peripheral registers are memory-mapped:
 * reading/writing a specific address in RAM space directly
 * controls the hardware. No function call needed — just a
 * pointer dereference through volatile to prevent the
 * compiler from optimising away our writes.
 * ========================================================= */

/* REG_WRITE / REG_READ : generic 32-bit register access */
#define REG_WRITE(addr, val)   (*((volatile uint32_t *)(addr)) = (val))
#define REG_READ(addr)         (*((volatile uint32_t *)(addr)))

/* SET_BITS / CLR_BITS : modify specific bits without touching others */
#define REG_SET_BIT(addr, bit)  REG_WRITE((addr), REG_READ(addr) | (bit))
#define REG_CLR_BIT(addr, bit)  REG_WRITE((addr), REG_READ(addr) & ~(bit))

/* Shorthand: address of an I2C register given port base + offset */
static uint32_t i2c_base[2] = { I2C0_BASE_ADDR, I2C1_BASE_ADDR };
#define I2C_REG(port, offset)   (i2c_base[(port)] + (offset))

/* CMD slot address: slot 0 is at +0x58, each next slot is +4 */
#define I2C_CMD_REG(port, n)    (I2C_REG(port, I2C_COMD0_REG) + (n) * 4)

/* --- Timeout expressed in busy-wait iterations ---
 * We poll the status register in a tight loop, so we need
 * a safety limit to avoid hanging forever if the device
 * disconnects or the bus is stuck in a low state. */
#define I2C_TIMEOUT_LOOPS  50000

/* =========================================================
 * Phase 1 — Timing calculation
 *
 * I2C bit timing is defined by the I2C specification:
 *
 *  Standard mode (100 kHz):
 *    SCL low  >= 4.7 µs
 *    SCL high >= 4.0 µs
 *    SDA hold after SCL fall >= 300 ns
 *    SDA setup before SCL rise >= 250 ns
 *    START hold >= 4.0 µs
 *    STOP setup >= 4.0 µs
 *
 *  Fast mode (400 kHz):
 *    SCL low  >= 1.3 µs
 *    SCL high >= 0.6 µs
 *    ...
 *
 * All timing registers count in APB clock cycles (80 MHz).
 *  1 cycle = 12.5 ns
 *  For 100 kHz: total period = 10 µs = 800 cycles
 *    → low  = 800 × 55% = 440 cycles (~5.5 µs, spec >= 4.7 µs ✓)
 *    → high = 800 × 45% = 360 cycles (~4.5 µs, spec >= 4.0 µs ✓)
 *
 * The ESP32 TRM says SCL_LOW_PERIOD and SCL_HIGH_PERIOD are
 * "the number of APB_CLK cycles for which SCL stays low/high".
 * ========================================================= */
static void i2c_set_timing(int port, uint32_t freq_hz)
{
    /* Total period in APB cycles */
    uint32_t period = APB_CLK_FREQ / freq_hz;

    /* Standard I2C duty cycle: ~50/50 but spec requires low > high
     * We give 55% to low and 45% to high to stay within spec */
    uint32_t scl_low  = (period * 55) / 100;
    uint32_t scl_high = period - scl_low;

    /* Hold and setup times — 1/8 of a period, minimum 4 cycles (50 ns).
     * At 400 kHz: period=200, /8=25 cycles = 312 ns (spec requires >= 300 ns). */
    uint32_t sda_hold   = period / 8;
    uint32_t sda_sample = period / 8;
    if (sda_hold < 4)   sda_hold   = 4;
    if (sda_sample < 4) sda_sample = 4;

    /* START and STOP conditions need a bit more time per spec */
    uint32_t start_hold  = period / 2;
    uint32_t start_setup = period / 2;  /* used for repeated START */
    uint32_t stop_hold   = period / 2;
    uint32_t stop_setup  = period / 2;

    REG_WRITE(I2C_REG(port, I2C_SCL_LOW_PERIOD_REG),   scl_low - 1);
    REG_WRITE(I2C_REG(port, I2C_SCL_HIGH_PERIOD_REG),  scl_high - 1);
    REG_WRITE(I2C_REG(port, I2C_SDA_HOLD_REG),         sda_hold);
    REG_WRITE(I2C_REG(port, I2C_SDA_SAMPLE_REG),       sda_sample);
    REG_WRITE(I2C_REG(port, I2C_SCL_START_HOLD_REG),   start_hold - 1);
    REG_WRITE(I2C_REG(port, I2C_SCL_RSTART_SETUP_REG), start_setup - 1);
    REG_WRITE(I2C_REG(port, I2C_SCL_STOP_HOLD_REG),    stop_hold - 1);
    REG_WRITE(I2C_REG(port, I2C_SCL_STOP_SETUP_REG),   stop_setup - 1);
}

/* =========================================================
 * GPIO configuration for I2C pins
 *
 * I2C is an open-drain bus: both SDA and SCL must be
 * driven low by the controller but can only be pulled high
 * by external pull-up resistors (typically 4.7kΩ for 100kHz
 * or 2.2kΩ for 400kHz, connected to 3.3V on ESP32).
 *
 * We configure the ESP32 GPIO matrix to route the I2C
 * peripheral signals to the chosen physical pins.
 * ========================================================= */
static void i2c_configure_gpio(int port, int sda_pin, int scl_pin)
{
    /* Signal indices in the ESP32 GPIO matrix.
     * The matrix lets you connect any peripheral to any GPIO.
     * Each peripheral has an "IN" signal (peripheral reads GPIO)
     * and an "OUT" signal (peripheral drives GPIO). */
    int sda_out_sig, sda_in_sig, scl_out_sig, scl_in_sig;

    if (port == 0) {
        sda_out_sig = I2CEXT0_SDA_OUT_IDX;
        sda_in_sig  = I2CEXT0_SDA_IN_IDX;
        scl_out_sig = I2CEXT0_SCL_OUT_IDX;
        scl_in_sig  = I2CEXT0_SCL_IN_IDX;
    } else {
        sda_out_sig = I2CEXT1_SDA_OUT_IDX;
        sda_in_sig  = I2CEXT1_SDA_IN_IDX;
        scl_out_sig = I2CEXT1_SCL_OUT_IDX;
        scl_in_sig  = I2CEXT1_SCL_IN_IDX;
    }

    /* Configure SDA pin as open-drain with internal pull-up.
     * Open-drain means the pin can only sink current (pull low);
     * releasing the line lets the external pull-up bring it high.
     * This is mandatory for I2C — never use push-pull mode. */
    gpio_set_direction(sda_pin, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode(sda_pin, GPIO_PULLUP_ONLY);

    /* Same for SCL — clock line is also open-drain */
    gpio_set_direction(scl_pin, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_pull_mode(scl_pin, GPIO_PULLUP_ONLY);

    /* Connect the I2C peripheral output to the physical GPIO pin
     * via the ESP32 GPIO matrix signal routing */
    gpio_matrix_out(sda_pin, sda_out_sig, false, false);
    gpio_matrix_out(scl_pin, scl_out_sig, false, false);

    /* Connect the physical GPIO input back to the I2C peripheral
     * so it can read SDA/SCL state (needed for ACK detection) */
    gpio_matrix_in(sda_pin, sda_in_sig, false);
    gpio_matrix_in(scl_pin, scl_in_sig, false);
}

/* =========================================================
 * i2c_init — bring up the I2C master peripheral
 *
 * Steps:
 *  1. Enable peripheral clock in DPORT
 *  2. Reset the I2C controller to clear any previous state
 *  3. Configure the control register for master mode
 *  4. Set bus timing according to requested frequency
 *  5. Configure GPIO pins
 *  6. Enable digital glitch filters on SDA and SCL
 * ========================================================= */
i2c_err_t i2c_init(int port, int sda_pin, int scl_pin, uint32_t freq_hz)
{
    /* Step 1: Enable the peripheral clock.
     * Without this the I2C registers are unresponsive — any
     * write just disappears into the void (learned this the
     * hard way by forgetting it once and wondering why nothing
     * worked at all). */
    if (port == 0)
        REG_SET_BIT(DPORT_PERIP_CLK_EN_REG, DPORT_I2C_EXT0_CLK_EN);
    else
        REG_SET_BIT(DPORT_PERIP_CLK_EN_REG, DPORT_I2C_EXT1_CLK_EN);

    /* Step 2: Assert reset, then release.
     * This clears the FIFO and all internal state machines.
     * Required after power-on or if recovering from a stuck bus. */
    if (port == 0) {
        REG_SET_BIT(DPORT_PERIP_RST_EN_REG, DPORT_I2C_EXT0_RST_EN);
        REG_CLR_BIT(DPORT_PERIP_RST_EN_REG, DPORT_I2C_EXT0_RST_EN);
    } else {
        REG_SET_BIT(DPORT_PERIP_RST_EN_REG, DPORT_I2C_EXT1_RST_EN);
        REG_CLR_BIT(DPORT_PERIP_RST_EN_REG, DPORT_I2C_EXT1_RST_EN);
    }

    /* Step 3: Configure the control register.
     * - SDA_FORCE_OUT + SCL_FORCE_OUT: pins are driven by peripheral
     * - MS_MODE: we are master on the bus
     * - CLK_EN: register clock must be on to read/write other registers
     * - TX/RX_LSB_FIRST = 0: I2C spec says MSB is sent first */
    REG_WRITE(I2C_REG(port, I2C_CTR_REG),
        I2C_CTR_SDA_FORCE_OUT  |
        I2C_CTR_SCL_FORCE_OUT  |
        I2C_CTR_MS_MODE        |
        I2C_CTR_CLK_EN
    );

    /* Step 4: Set timing for requested bus frequency */
    i2c_set_timing(port, freq_hz);

    /* Step 5: Route peripheral signals to the chosen GPIO pins */
    i2c_configure_gpio(port, sda_pin, scl_pin);

    /* Step 6: Enable digital glitch filter.
     * Rejects pulses shorter than ~50 ns (4 APB cycles) on SCL/SDA.
     * This improves noise immunity — especially important in automotive
     * environments where EMI is strong. The filter adds a tiny delay
     * but well within spec at both 100kHz and 400kHz. */
    REG_WRITE(I2C_REG(port, I2C_SCL_FILTER_CFG_REG), (1 << 3) | 4);  /* en + threshold */
    REG_WRITE(I2C_REG(port, I2C_SDA_FILTER_CFG_REG), (1 << 3) | 4);

    /* Timeout: if the bus stays busy longer than ~25ms, abort.
     * Value is in APB cycles: 80MHz * 0.025s = 2_000_000 cycles */
    REG_WRITE(I2C_REG(port, I2C_TO_REG), 2000000);

    /* Clear any pending interrupts left from reset */
    REG_WRITE(I2C_REG(port, I2C_INT_CLR_REG), 0xFFFFFFFF);

    ESP_LOGI(TAG, "I2C port %d initialised on SDA=%d SCL=%d @ %u Hz",
             port, sda_pin, scl_pin, (unsigned)freq_hz);
    return I2C_OK;
}

/* =========================================================
 * Transaction engine
 *
 * The ESP32 I2C controller executes a list of "commands"
 * that you write into CMD0..CMD15 registers before firing.
 * Each command describes one atomic I2C operation:
 *   RSTART → put START condition on bus
 *   WRITE  → send N bytes from TX FIFO
 *   READ   → receive N bytes into RX FIFO
 *   STOP   → put STOP condition on bus
 *
 * For a typical master write to address 0x3C:
 *   CMD0: RSTART
 *   CMD1: WRITE 1 byte (the address byte = addr<<1 | 0)
 *   CMD2: WRITE N bytes (the data)
 *   CMD3: STOP
 *   Then: load (addr<<1|0) into TX FIFO, followed by data bytes
 *   Then: fire TRANS_START in CTR
 *   Then: poll until TRANS_COMPLETE interrupt fires
 * ========================================================= */

/* Wait for transaction to complete, return error if timeout */
static i2c_err_t i2c_wait_done(int port)
{
    uint32_t timeout = I2C_TIMEOUT_LOOPS;

    while (timeout--) {
        uint32_t intraw = REG_READ(I2C_REG(port, I2C_INT_RAW_REG));

        /* Check for various error conditions first */
        if (intraw & I2C_INT_ACK_ERR) {
            REG_WRITE(I2C_REG(port, I2C_INT_CLR_REG), 0xFFFFFFFF);
            return I2C_ERR_NACK;
        }
        if (intraw & I2C_INT_ARBITRATION_LOST) {
            REG_WRITE(I2C_REG(port, I2C_INT_CLR_REG), 0xFFFFFFFF);
            return I2C_ERR_ARB;
        }
        if (intraw & I2C_INT_TIME_OUT) {
            REG_WRITE(I2C_REG(port, I2C_INT_CLR_REG), 0xFFFFFFFF);
            return I2C_ERR_TIMEOUT;
        }
        /* Success: transaction finished cleanly */
        if (intraw & I2C_INT_TRANS_COMPLETE) {
            REG_WRITE(I2C_REG(port, I2C_INT_CLR_REG), 0xFFFFFFFF);
            return I2C_OK;
        }
    }

    /* We exhausted our polling budget — bus is probably stuck */
    return I2C_ERR_TIMEOUT;
}

/* Reset FIFO and command list before each new transaction.
 * TRM table 11-3: I2C_FIFO_CONF_REG
 *   bit 12 = rx_fifo_rst  (1 = hold in reset, 0 = normal)
 *   bit 11 = tx_fifo_rst  (same)
 * Write 1 to assert reset, then 0 to release. */
static void i2c_reset_fifo(int port)
{
    uint32_t val = REG_READ(I2C_REG(port, I2C_FIFO_CONF_REG));
    REG_WRITE(I2C_REG(port, I2C_FIFO_CONF_REG), val | (1 << 12) | (1 << 11));
    REG_WRITE(I2C_REG(port, I2C_FIFO_CONF_REG), val & ~((1 << 12) | (1 << 11)));
}

/* =========================================================
 * i2c_write — send bytes to a 7-bit I2C slave address
 *
 * The I2C address byte is formatted as: [addr7..1][R/W]
 *   - R/W = 0 → write transaction
 *   - R/W = 1 → read transaction
 * We left-shift the 7-bit address and OR in the direction bit.
 * ========================================================= */
i2c_err_t i2c_write(int port, uint8_t addr, const uint8_t *data, size_t len, bool stop)
{
    /* Safety: maximum FIFO capacity is 32 bytes.
     * 1 slot is used by the address byte, so max data is 31.
     * len=0 is valid (address-only probe, used for bus scan). */
    if (len > 31)
        return I2C_ERR_BUS;

    i2c_reset_fifo(port);
    REG_WRITE(I2C_REG(port, I2C_INT_CLR_REG), 0xFFFFFFFF);

    /* Build the command list in CMD0..CMDn registers */
    int cmd_idx = 0;

    /* CMD0: START — put the START condition on the bus.
     * This signals all slaves to wake up and listen for their address.
     * ack_en/ack_exp/ack_val are ignored for START/STOP commands. */
    REG_WRITE(I2C_CMD_REG(port, cmd_idx++),
        I2C_CMD(I2C_CMD_RSTART, 0, 0, 0, 0));

    /* CMD1: WRITE 1 byte — the address byte from the TX FIFO.
     * ack_en=1: after sending the byte, check that the slave ACKed.
     * ack_exp=0: we expect ACK (not NACK).
     * ack_val=0: the ACK value we check against (0 = pulled low by slave). */
    REG_WRITE(I2C_CMD_REG(port, cmd_idx++),
        I2C_CMD(I2C_CMD_WRITE, 1, 1, 0, 0));

    /* CMD2: WRITE N bytes — the actual data payload */
    if (len > 0) {
        REG_WRITE(I2C_CMD_REG(port, cmd_idx++),
            I2C_CMD(I2C_CMD_WRITE, len, 1, 0, 0));
    }

    /* CMD3 (optional): STOP — release the bus.
     * If stop=false, the caller plans to send a REPEATED START next
     * (used in read-after-write operations like "set register then read"). */
    if (stop) {
        REG_WRITE(I2C_CMD_REG(port, cmd_idx++),
            I2C_CMD(I2C_CMD_STOP, 0, 0, 0, 0));
    }

    /* Load the TX FIFO: first the address byte, then the data.
     * Writing to I2C_FIFO_DATA_REG pushes one byte into the FIFO.
     * The hardware reads from the FIFO as it executes WRITE commands. */
    REG_WRITE(I2C_REG(port, I2C_FIFO_DATA_REG), ((uint32_t)addr << 1) | 0x00U); /* 0 = write */
    for (size_t i = 0; i < len; i++) {
        REG_WRITE(I2C_REG(port, I2C_FIFO_DATA_REG), data[i]);
    }

    /* Fire the transaction: set TRANS_START bit in control register.
     * The hardware immediately starts executing the command list.
     * The bit auto-clears when the transaction begins. */
    REG_SET_BIT(I2C_REG(port, I2C_CTR_REG), I2C_CTR_TRANS_START);

    return i2c_wait_done(port);
}

/* =========================================================
 * i2c_read — receive bytes from a 7-bit I2C slave address
 *
 * Protocol:
 *   START → address byte (addr<<1 | 1) → slave ACKs →
 *   slave sends N bytes → master ACKs each one →
 *   master sends NACK on last byte → STOP
 *
 * The NACK on the last byte tells the slave "stop sending,
 * I have received everything I need". This is required by
 * the I2C specification — forgetting it causes the slave to
 * keep the SDA line low (stuck bus) on many devices.
 * ========================================================= */
i2c_err_t i2c_read(int port, uint8_t addr, uint8_t *data, size_t len)
{
    /* RX FIFO has 32 independent slots (unlike TX where 1 is used by address).
     * len=0 makes no sense for a read, so reject it. */
    if (len == 0 || len > 32)
        return I2C_ERR_BUS;

    i2c_reset_fifo(port);
    REG_WRITE(I2C_REG(port, I2C_INT_CLR_REG), 0xFFFFFFFF);

    int cmd_idx = 0;

    /* CMD0: START */
    REG_WRITE(I2C_CMD_REG(port, cmd_idx++),
        I2C_CMD(I2C_CMD_RSTART, 0, 0, 0, 0));

    /* CMD1: WRITE address byte (read direction = bit 0 set to 1) */
    REG_WRITE(I2C_CMD_REG(port, cmd_idx++),
        I2C_CMD(I2C_CMD_WRITE, 1, 1, 0, 0));

    /* CMD2: READ (len-1) bytes, master ACKs each one (ack_val=0).
     * ack_en=0 here — we are the master, we generate ACK,
     * not check it. The hardware auto-ACKs for us. */
    if (len > 1) {
        REG_WRITE(I2C_CMD_REG(port, cmd_idx++),
            I2C_CMD(I2C_CMD_READ, len - 1, 0, 0, 0));  /* ACK each byte */
    }

    /* CMD3: READ the final byte, master sends NACK (ack_val=1).
     * This is the "I am done reading" signal to the slave. */
    REG_WRITE(I2C_CMD_REG(port, cmd_idx++),
        I2C_CMD(I2C_CMD_READ, 1, 0, 0, 1));             /* NACK last byte */

    /* CMD4: STOP — release bus */
    REG_WRITE(I2C_CMD_REG(port, cmd_idx++),
        I2C_CMD(I2C_CMD_STOP, 0, 0, 0, 0));

    /* Load address byte into TX FIFO (R/W bit = 1 for read) */
    REG_WRITE(I2C_REG(port, I2C_FIFO_DATA_REG), ((uint32_t)addr << 1) | 0x01U);

    /* Fire */
    REG_SET_BIT(I2C_REG(port, I2C_CTR_REG), I2C_CTR_TRANS_START);

    i2c_err_t err = i2c_wait_done(port);
    if (err != I2C_OK)
        return err;

    /* Drain the RX FIFO: bytes arrive in order, one per register read */
    uint32_t sr = REG_READ(I2C_REG(port, I2C_SR_REG));
    uint32_t rx_count = (sr & I2C_SR_RXFIFO_CNT_MASK) >> I2C_SR_RXFIFO_CNT_SHIFT;

    for (uint32_t i = 0; i < rx_count && i < len; i++) {
        data[i] = (uint8_t)(REG_READ(I2C_REG(port, I2C_FIFO_DATA_REG)) & 0xFF);
    }

    return I2C_OK;
}

/* =========================================================
 * i2c_write_reg — write one byte to a register of a slave
 *
 * This is the most common I2C operation: send [addr, reg, val]
 * in a single transaction. Used heavily by the SSD1306 driver.
 * ========================================================= */
i2c_err_t i2c_write_reg(int port, uint8_t addr, uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = { reg, value };
    return i2c_write(port, addr, buf, 2, true);
}
