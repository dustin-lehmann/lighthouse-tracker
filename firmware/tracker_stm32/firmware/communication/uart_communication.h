/*
 * uart_communication.h
 *
 *  Multi-UART, bidirectional, framed message bus. Transmits (broadcast) the same
 *  framed messages on every registered UART and parses incoming frames from any
 *  of them, dispatching to a single message handler. Interrupt driven (TX ring
 *  buffer + RX byte parser per link), so it never blocks the main loop or the
 *  TS4231 capture interrupts.
 *
 *  Frame:  0xAA 0x55 | type | len_lo len_hi | payload | crc8   (see messages.h)
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#ifndef FIRMWARE_COMMUNICATION_UART_COMMUNICATION_H_
#define FIRMWARE_COMMUNICATION_UART_COMMUNICATION_H_

#include "stm32f4xx_hal.h"
#include "messages.h"
#include <stdint.h>
#include <stdarg.h>

enum class LogLevel : uint8_t { Off = 0, Error, Warn, Info, Debug, Trace };

class UART_communication {
public:
	static constexpr uint8_t FRAME_SYNC0 = 0xAA;
	static constexpr uint8_t FRAME_SYNC1 = 0x55;
	static constexpr int     MAX_LINKS   = 2;

	// Called on every successfully received (CRC-valid) frame, from any link.
	typedef void (*MsgHandler)(MsgType type, const uint8_t *payload, uint16_t len, void *ctx);

	void init();
	// Register a UART (e.g. &huart1 / &huart6). Enables its NVIC + RX interrupt.
	void addLink(UART_HandleTypeDef *huart, IRQn_Type irqn);
	void setMessageHandler(MsgHandler h, void *ctx) { handler_ = h; hctx_ = ctx; }

	void     setLevel(LogLevel l) { level_ = l; }
	LogLevel level() const { return level_; }

	// Broadcast a framed message to all links (non-blocking; drops if full).
	void send(MsgType type, const void *payload, uint16_t len);

	// Leveled text loggers (printf-style, gated by the threshold).
	void errorf(const char *fmt, ...);
	void warnf(const char *fmt, ...);
	void infof(const char *fmt, ...);
	void debugf(const char *fmt, ...);
	void tracef(const char *fmt, ...);
	void initf(const char *fmt, ...);
	void statusf(const char *fmt, ...);

	uint32_t txDropped() const;

	// Called from the USART IRQ handlers (handles TX + RX for the matching link).
	void onIRQ(UART_HandleTypeDef *huart);

private:
	static constexpr uint16_t TX_BUF  = 4096; // power of two
	static constexpr uint16_t TX_MASK = TX_BUF - 1;
	static constexpr uint16_t RX_MAX  = 64;   // max payload we accept

	struct Link {
		UART_HandleTypeDef *huart = nullptr;
		volatile uint8_t  tx[TX_BUF];
		volatile uint16_t head = 0, tail = 0;
		volatile uint32_t dropped = 0;
		// RX frame parser
		uint8_t  rstate = 0;
		uint8_t  rtype = 0;
		uint16_t rlen = 0, ridx = 0;
		uint8_t  rcrc = 0;
		uint8_t  rbuf[RX_MAX];
	};

	void pushByte(Link &L, uint8_t b);
	void startTx(Link &L);
	void rxByte(Link &L, uint8_t b);
	void vlog(LogLevel lvl, MsgType type, const char *fmt, va_list ap);

	Link       links_[MAX_LINKS];
	int        nlinks_ = 0;
	LogLevel   level_ = LogLevel::Info;
	MsgHandler handler_ = nullptr;
	void      *hctx_ = nullptr;
};

#endif /* FIRMWARE_COMMUNICATION_UART_COMMUNICATION_H_ */
