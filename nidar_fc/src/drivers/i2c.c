/* ============================================================================
 * i2c.c - Polling I2C master driver for THEJAS32 (IIC0/IIC1/IIC8).
 * Every hardware wait loop uses IIC_TIMEOUT so a disconnected or faulty sensor
 * can never freeze the 250 Hz flight loop. Hardware FIFO depth is 16 bytes.
 * ============================================================================ */

#include "i2c.h"
#include "../platform.h"

/* Register offsets verified from vega-bsp Wire8.h */
#define IIC_REG_CR    0x00UL
#define IIC_REG_SR0   0x01UL
#define IIC_REG_SR1   0x02UL
#define IIC_REG_TxFF  0x04UL
#define IIC_REG_RxFF  0x05UL
#define IIC_REG_CHL   0x06UL
#define IIC_REG_CHH   0x07UL
#define IIC_REG_CHHL  0x08UL
#define IIC_REG_CHHH  0x09UL
#define IIC_REG_TxCLR 0x0AUL

#define IIC_SR0_RxC   (1U << 7)
#define IIC_SR0_RxFFE (1U << 6)
#define IIC_SR0_TxC   (1U << 4)
#define IIC_SR0_TxFFE (1U << 3)
#define IIC_SR0_TxFFF (1U << 2)
#define IIC_SR0_STPS  (1U << 1)
#define IIC_SR0_STAS  (1U << 0)

#define IIC_SR1_NACK  (1U << 0)

#define IIC_TIMEOUT   50000U

static uintptr_t i2c_base(uint8_t id) {
    if (id == 1) return IIC1_BASE_ADDR;
    if (id == 8) return IIC_ADC_ADDR;
    return IIC0_BASE_ADDR;
}

static int wait_mask(uintptr_t addr, uint8_t mask, uint8_t want_set) {
    uint32_t tries = IIC_TIMEOUT;
    if (want_set) {
        while (((REG8(addr) & mask) != mask) && --tries) {}
    } else {
        while (((REG8(addr) & mask) == mask) && --tries) {}
    }
    return (tries > 0U) ? 0 : -1;
}

void i2c_init(uint8_t id, uint32_t clock_hz) {
    uintptr_t base = i2c_base(id);
    REG8(base + IIC_REG_TxCLR) = 0xFFU;
    mem_fence();

    uint16_t ch  = (uint16_t)(F_CPU / (2UL * clock_hz));  /* Half clock period divider */
    uint16_t chh = (uint16_t)(F_CPU / (4UL * clock_hz));  /* Quarter clock period divider */
    REG8(base + IIC_REG_CHL)  = (uint8_t)(ch & 0xFFU);
    REG8(base + IIC_REG_CHH)  = (uint8_t)((ch >> 8) & 0xFFU);
    REG8(base + IIC_REG_CHHL) = (uint8_t)(chh & 0xFFU);
    REG8(base + IIC_REG_CHHH) = (uint8_t)((chh >> 8) & 0xFFU);
    mem_fence();
}

static int i2c_write_bytes(uint8_t id, uint8_t addr7, const uint8_t *data, uint8_t len) {
    uintptr_t base = i2c_base(id);

    REG8(base + IIC_REG_TxCLR) = 0xFFU;
    if (wait_mask(base + IIC_REG_SR0, IIC_SR0_TxFFE, 1) != 0) return -1;

    REG8(base + IIC_REG_CR) = 0x01U; /* START */
    mem_fence();
    if (wait_mask(base + IIC_REG_SR0, IIC_SR0_STAS, 1) != 0) return -2;

    if (wait_mask(base + IIC_REG_SR0, IIC_SR0_TxFFF, 0) != 0) return -3;
    REG8(base + IIC_REG_TxFF) = (uint8_t)((addr7 << 1) | 0U);
    mem_fence();

    if (wait_mask(base + IIC_REG_SR0, IIC_SR0_TxC, 1) != 0) return -4;
    if (REG8(base + IIC_REG_SR1) & IIC_SR1_NACK) {
        wait_mask(base + IIC_REG_SR0, IIC_SR0_STPS, 1);
        return -5; /* NACK address */
    }

    for (uint8_t i = 0; i < len; i++) {
        if (wait_mask(base + IIC_REG_SR0, IIC_SR0_TxFFF, 0) != 0) return -6;
        REG8(base + IIC_REG_TxFF) = data[i];
        mem_fence();
        if (wait_mask(base + IIC_REG_SR0, IIC_SR0_TxC, 1) != 0) return -7;
        if (REG8(base + IIC_REG_SR1) & IIC_SR1_NACK) {
            wait_mask(base + IIC_REG_SR0, IIC_SR0_STPS, 1);
            return -8; /* NACK data */
        }
    }

    REG8(base + IIC_REG_CR) = 0x02U; /* STOP */
    mem_fence();
    if (wait_mask(base + IIC_REG_SR0, IIC_SR0_STPS, 1) != 0) return -9;
    return 0;
}

int i2c_probe(uint8_t id, uint8_t addr7) {
    return i2c_write_bytes(id, addr7, 0, 0);
}

int i2c_write_reg(uint8_t id, uint8_t addr7, uint8_t reg, uint8_t val) {
    uint8_t payload[2] = { reg, val };
    return i2c_write_bytes(id, addr7, payload, 2);
}

int i2c_read_regs(uint8_t id, uint8_t addr7, uint8_t reg, uint8_t *buf, uint8_t len) {
    if (len == 0U || len > 16U) return -1;

    /* Select starting register */
    int rc = i2c_write_bytes(id, addr7, &reg, 1);
    if (rc != 0) return rc;

    /* Hardware requires read byte count encoded in CR bits [6:2] + START bit (0x01) */
    uintptr_t base = i2c_base(id);
    REG8(base + IIC_REG_CR) = (uint8_t)(((uint32_t)len << 2) | 0x01U);
    mem_fence();

    if (wait_mask(base + IIC_REG_SR0, IIC_SR0_TxFFF, 0) != 0) return -10;
    REG8(base + IIC_REG_TxFF) = (uint8_t)((addr7 << 1) | 1U);  /* 7-bit addr + READ bit (1) */
    mem_fence();

    if (wait_mask(base + IIC_REG_SR0, IIC_SR0_TxC, 1) != 0) return -11;
    if (REG8(base + IIC_REG_SR1) & IIC_SR1_NACK) {
        wait_mask(base + IIC_REG_SR0, IIC_SR0_STPS, 1);
        return -12;
    }

    if (wait_mask(base + IIC_REG_SR0, IIC_SR0_RxC, 1) != 0) return -13;
    for (uint8_t i = 0; i < len; i++) {
        if (wait_mask(base + IIC_REG_SR0, IIC_SR0_RxFFE, 0) != 0) return -14;
        buf[i] = REG8(base + IIC_REG_RxFF);
    }

    if (wait_mask(base + IIC_REG_SR0, IIC_SR0_STPS, 1) != 0) return -15;
    REG8(base + IIC_REG_CR) = 0x02U; /* STOP */
    mem_fence();
    wait_mask(base + IIC_REG_SR0, IIC_SR0_STPS, 1);
    return 0;
}
