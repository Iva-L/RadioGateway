/**
 ******************************************************************************
 * @file    rfm9x.h
 * @brief   Bare-metal SX1276/8 (Adafruit RFM9X/RFM95W) LoRa register driver
 *          for the RadioGateway ground bridge. No RTOS, no F Prime.
 *
 * Register addresses, bit fields, and the TX/RX register-write sequences are
 * transcribed from the fprime-stm32-baremetal-reference project's own
 * datasheet-grounded implementation at
 * lib/fprime-sensors/fprime-sensors/Rfm9X/Components/Rfm9XManager/
 * {Rfm9XRadio.hpp,Rfm9XManager.cpp,Rfm9XHelpers.cpp} -- not re-derived.
 * Configured for the project's fixed test profile: 915 MHz, SF7, 125 kHz
 * bandwidth, coding rate 4/5, 13 dBm (see Checklist.md "Test profile").
 ******************************************************************************
 */

#ifndef RFM9X_H
#define RFM9X_H

#include <stdint.h>
#include <stdbool.h>

/* Maximum LoRa payload: RegPayloadLength/RegRxNbBytes are one byte wide. */
#define RFM9X_MAX_PAYLOAD_LEN 255

/**
 * @brief Reset, detect, and configure the radio for the fixed test profile.
 *        Pulses NRESET, confirms RegVersion, walks the SLEEP -> LongRangeMode
 *        -> STANDBY mode-entry sequence, writes the modem profile, and
 *        leaves the radio in RX_CONTINUOUS listening for packets.
 * @retval true on success, false if RegVersion did not read back 0x12.
 */
bool rfm9x_init(void);

/**
 * @brief Non-blocking check for a received packet. Call every main-loop
 *        iteration. Drops CRC-failed packets silently (returns false).
 * @param buf Destination buffer, must be at least RFM9X_MAX_PAYLOAD_LEN bytes.
 * @param len Set to the received packet length on success.
 * @retval true if a valid packet was copied into buf/len.
 */
bool rfm9x_poll_rx(uint8_t *buf, uint8_t *len);

/**
 * @brief Blocking transmit: stages the payload into the FIFO, keys the
 *        transmitter, waits for TxDone (bounded by RFM9X_TX_DONE_TIMEOUT_MS),
 *        and restores RX_CONTINUOUS listening before returning. Safe to
 *        block here now that uplink UART RX runs on DMA (HAL_UARTEx_
 *        ReceiveToIdle_DMA) -- the DMA controller keeps capturing incoming
 *        bytes into the ring buffer independently of the CPU, so a second
 *        command arriving mid-transmit is no longer lost (previously this
 *        busy-wait starved the single-byte DR register polled from main()).
 * @param data Payload bytes, 1..RFM9X_MAX_PAYLOAD_LEN.
 * @param len Payload length.
 * @retval true on success, false on invalid size or TxDone timeout.
 */
bool rfm9x_transmit(const uint8_t *data, uint8_t len);

#endif /* RFM9X_H */
