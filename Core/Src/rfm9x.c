/**
 ******************************************************************************
 * @file    rfm9x.c
 * @brief   Bare-metal SX1276/8 (Adafruit RFM9X/RFM95W) LoRa register driver.
 *          See rfm9x.h for the provenance of the register map and sequences.
 ******************************************************************************
 */

#include "rfm9x.h"
#include "main.h"
#include "spi.h"
#include "usart.h"
#include <string.h>

/* ---------------------------------------------------------------------- */
/* Register addresses (datasheet section 6.1/6.4), transcribed from        */
/* Rfm9XRadio.hpp's Reg namespace -- only the subset this bridge needs.    */
/* ---------------------------------------------------------------------- */
#define REG_FIFO 0x00
#define REG_OP_MODE 0x01
#define REG_FRF_MSB 0x06
#define REG_FRF_MID 0x07
#define REG_FRF_LSB 0x08
#define REG_PA_CONFIG 0x09
#define REG_OCP 0x0B
#define REG_FIFO_ADDR_PTR 0x0D
#define REG_FIFO_TX_BASE_ADDR 0x0E
#define REG_FIFO_RX_BASE_ADDR 0x0F
#define REG_FIFO_RX_CURRENT_ADDR 0x10
#define REG_IRQ_FLAGS 0x12
#define REG_RX_NB_BYTES 0x13
#define REG_MODEM_CONFIG_1 0x1D
#define REG_MODEM_CONFIG_2 0x1E
#define REG_SYMB_TIMEOUT_LSB 0x1F
#define REG_PREAMBLE_MSB 0x20
#define REG_PREAMBLE_LSB 0x21
#define REG_PAYLOAD_LENGTH 0x22
#define REG_MAX_PAYLOAD_LENGTH 0x23
#define REG_MODEM_CONFIG_3 0x26
#define REG_DIO_MAPPING_1 0x40
#define REG_VERSION 0x42
#define REG_PA_DAC 0x4D

/* RegOpMode bit fields. */
#define MODE_LONG_RANGE_MODE 0x80
#define MODE_SLEEP 0x00
#define MODE_STANDBY 0x01
#define MODE_TX 0x03
#define MODE_RX_CONTINUOUS 0x05

/* RegIrqFlags bit masks. */
#define IRQ_RX_DONE 0x40
#define IRQ_PAYLOAD_CRC_ERROR 0x20
#define IRQ_TX_DONE 0x08

/* RegDioMapping1 Dio0Mapping field values. */
#define DIO0_MAPPING_RX_DONE 0x00
#define DIO0_MAPPING_TX_DONE 0x40

/* SPI address byte framing. */
#define SPI_WRITE_FLAG 0x80
#define SPI_ADDRESS_MASK 0x7F

#define VERSION_VALUE 0x12
#define FIFO_BASE_ADDR 0x00

/* Fixed test profile (Checklist.md "Test profile"): 915 MHz, SF7, BW125kHz,
 * CR4/5, 13 dBm. Frf = freqHz * 2^19 / 32MHz (datasheet section 6.4). */
#define RFM9X_FRF 0xE4C000 /* frequencyToFrf(915000000) = 915000000 * 2^19 / 32MHz */
#define RFM9X_MODEM_CONFIG_1 0x72 /* Bw125kHz(0x70) | CodingRate4_5(0x02) */
#define RFM9X_MODEM_CONFIG_2 0x74 /* SF7(0x70) | RxPayloadCrcOn(0x04) */
#define RFM9X_PA_CONFIG 0xCB     /* PaSelect|MaxPower|OutputPower -> 13 dBm */
#define RFM9X_OCP 0x2B
#define RFM9X_PA_DAC 0x84
#define RFM9X_SYMB_TIMEOUT_LSB 0x64
#define RFM9X_PREAMBLE_MSB 0x00
#define RFM9X_PREAMBLE_LSB 0x08
#define RFM9X_MODEM_CONFIG_3 0x00 /* SF7/BW125 does not need LowDataRateOptimize */

/* TxDone wait ceiling, matching Rfm9XManagerCfg.fpp's TX_DONE_TIMEOUT_MS. */
#define RFM9X_TX_DONE_TIMEOUT_MS 5000U

static void cs_low(void) {
    HAL_GPIO_WritePin(RFM9X_CS_GPIO_Port, RFM9X_CS_Pin, GPIO_PIN_RESET);
}

static void cs_high(void) {
    HAL_GPIO_WritePin(RFM9X_CS_GPIO_Port, RFM9X_CS_Pin, GPIO_PIN_SET);
}

static uint8_t read_register(uint8_t address) {
    uint8_t tx[2] = {(uint8_t)(address & SPI_ADDRESS_MASK), 0};
    uint8_t rx[2] = {0};
    cs_low();
    HAL_SPI_TransmitReceive(&hspi2, tx, rx, 2, HAL_MAX_DELAY);
    cs_high();
    return rx[1];
}

static void write_register(uint8_t address, uint8_t value) {
    uint8_t tx[2] = {(uint8_t)((address & SPI_ADDRESS_MASK) | SPI_WRITE_FLAG), value};
    uint8_t rx[2];
    cs_low();
    HAL_SPI_TransmitReceive(&hspi2, tx, rx, 2, HAL_MAX_DELAY);
    cs_high();
}

static void read_fifo_burst(uint8_t *dest, uint8_t len) {
    uint8_t addr = REG_FIFO & SPI_ADDRESS_MASK;
    uint8_t dummy_rx;
    cs_low();
    HAL_SPI_TransmitReceive(&hspi2, &addr, &dummy_rx, 1, HAL_MAX_DELAY);
    for (uint8_t i = 0; i < len; i++) {
        uint8_t tx_zero = 0;
        HAL_SPI_TransmitReceive(&hspi2, &tx_zero, &dest[i], 1, HAL_MAX_DELAY);
    }
    cs_high();
}

static void write_fifo_burst(const uint8_t *src, uint8_t len) {
    uint8_t addr = (REG_FIFO & SPI_ADDRESS_MASK) | SPI_WRITE_FLAG;
    uint8_t dummy_rx;
    cs_low();
    HAL_SPI_TransmitReceive(&hspi2, &addr, &dummy_rx, 1, HAL_MAX_DELAY);
    for (uint8_t i = 0; i < len; i++) {
        uint8_t src_byte = src[i];
        HAL_SPI_TransmitReceive(&hspi2, &src_byte, &dummy_rx, 1, HAL_MAX_DELAY);
    }
    cs_high();
}

static void reset_pulse(void) {
    /* NRESET LOW >=100us, then HIGH, then settle (datasheet section 7.2.2;
     * hold/settle values match Rfm9XManagerCfg.fpp's RESET_HOLD_MS/
     * RESET_SETTLE_MS doc comments). */
    HAL_GPIO_WritePin(RFM9X_RST_GPIO_Port, RFM9X_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(RFM9X_RST_GPIO_Port, RFM9X_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(6);
}

bool rfm9x_init(void) {
    reset_pulse();

    if (read_register(REG_VERSION) != VERSION_VALUE) {
        return false;
    }

    /* LoRa-mode entry requires three writes (datasheet section 6.4):
     * SLEEP -> LongRangeMode|SLEEP -> LongRangeMode|STANDBY. */
    write_register(REG_OP_MODE, MODE_SLEEP);
    write_register(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_SLEEP);
    write_register(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_STANDBY);

    write_register(REG_FRF_MSB, (uint8_t)(RFM9X_FRF >> 16));
    write_register(REG_FRF_MID, (uint8_t)(RFM9X_FRF >> 8));
    write_register(REG_FRF_LSB, (uint8_t)(RFM9X_FRF & 0xFF));
    write_register(REG_PA_CONFIG, RFM9X_PA_CONFIG);
    write_register(REG_OCP, RFM9X_OCP);
    write_register(REG_PA_DAC, RFM9X_PA_DAC);
    write_register(REG_MODEM_CONFIG_1, RFM9X_MODEM_CONFIG_1);
    write_register(REG_MODEM_CONFIG_2, RFM9X_MODEM_CONFIG_2);
    write_register(REG_SYMB_TIMEOUT_LSB, RFM9X_SYMB_TIMEOUT_LSB);
    write_register(REG_PREAMBLE_MSB, RFM9X_PREAMBLE_MSB);
    write_register(REG_PREAMBLE_LSB, RFM9X_PREAMBLE_LSB);
    write_register(REG_MAX_PAYLOAD_LENGTH, RFM9X_MAX_PAYLOAD_LEN);
    write_register(REG_FIFO_TX_BASE_ADDR, FIFO_BASE_ADDR);
    write_register(REG_FIFO_RX_BASE_ADDR, FIFO_BASE_ADDR);
    write_register(REG_DIO_MAPPING_1, DIO0_MAPPING_RX_DONE);
    write_register(REG_MODEM_CONFIG_3, RFM9X_MODEM_CONFIG_3);

    write_register(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_RX_CONTINUOUS);
    return true;
}

bool rfm9x_poll_rx(uint8_t *buf, uint8_t *len) {
    uint8_t flags = read_register(REG_IRQ_FLAGS);
    if ((flags & IRQ_RX_DONE) == 0) {
        return false;
    }

    /* Write-1-to-clear RxDone and any CRC error before leaving, so
     * RX_CONTINUOUS is ready for the next packet. */
    write_register(REG_IRQ_FLAGS, IRQ_RX_DONE | IRQ_PAYLOAD_CRC_ERROR);

    if ((flags & IRQ_PAYLOAD_CRC_ERROR) != 0) {
        return false;
    }

    uint8_t rx_len = read_register(REG_RX_NB_BYTES);
    if ((rx_len == 0) || (rx_len > RFM9X_MAX_PAYLOAD_LEN)) {
        return false;
    }

    /* Move the FIFO pointer to the start of the packet just received
     * before reading it out (datasheet section 4.1.5). */
    uint8_t current_addr = read_register(REG_FIFO_RX_CURRENT_ADDR);
    write_register(REG_FIFO_ADDR_PTR, current_addr);
    read_fifo_burst(buf, rx_len);

    *len = rx_len;
    return true;
}

bool rfm9x_transmit(const uint8_t *data, uint8_t len) {
    if ((data == NULL) || (len == 0)) {
        return false;
    }

    write_register(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_STANDBY);
    write_register(REG_FIFO_ADDR_PTR, FIFO_BASE_ADDR);
    write_register(REG_PAYLOAD_LENGTH, len);
    write_register(REG_DIO_MAPPING_1, DIO0_MAPPING_TX_DONE);
    write_fifo_burst(data, len);
    write_register(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_TX);

    uint32_t start_tick = HAL_GetTick();
    bool tx_done = false;
    while ((HAL_GetTick() - start_tick) < RFM9X_TX_DONE_TIMEOUT_MS) {
        if ((read_register(REG_IRQ_FLAGS) & IRQ_TX_DONE) != 0) {
            tx_done = true;
            break;
        }
    }

    write_register(REG_IRQ_FLAGS, IRQ_TX_DONE);
    write_register(REG_DIO_MAPPING_1, DIO0_MAPPING_RX_DONE);
    write_register(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_RX_CONTINUOUS);

    return tx_done;
}
