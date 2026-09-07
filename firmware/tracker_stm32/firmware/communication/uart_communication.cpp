/*
 * uart_communication.cpp
 *
 *  See uart_communication.h. Multi-link framed bus: interrupt-driven TX ring +
 *  RX byte parser per UART. TX is broadcast to all links; RX frames from any link
 *  are dispatched to a single handler.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#include "uart_communication.h"
#include <stdio.h>

static UART_communication *s_self = nullptr;

static inline uint8_t crc8_update(uint8_t crc, uint8_t b) {
	crc ^= b;
	for (uint8_t i = 0; i < 8; i++)
		crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
	return crc;
}

void UART_communication::init() {
	nlinks_ = 0;
	handler_ = nullptr; hctx_ = nullptr;
	s_self = this;
}

void UART_communication::addLink(UART_HandleTypeDef *huart, IRQn_Type irqn) {
	if (nlinks_ >= MAX_LINKS) return;
	Link &L = links_[nlinks_++];
	L.huart = huart;
	L.head = L.tail = 0; L.dropped = 0;
	L.rstate = 0;
	HAL_NVIC_SetPriority(irqn, 6, 0); // below TS4231 capture (prio 5)
	HAL_NVIC_EnableIRQ(irqn);
	__HAL_UART_ENABLE_IT(huart, UART_IT_RXNE); // receive interrupt
}

void UART_communication::pushByte(Link &L, uint8_t b) {
	uint16_t next = (uint16_t)((L.head + 1) & TX_MASK);
	if (next == L.tail) { L.dropped++; return; }
	L.tx[L.head] = b;
	L.head = next;
}

void UART_communication::startTx(Link &L) {
	__HAL_UART_ENABLE_IT(L.huart, UART_IT_TXE);
}

void UART_communication::send(MsgType type, const void *payload, uint16_t len) {
	if (len > 512) return;
	const uint8_t *p = static_cast<const uint8_t *>(payload);
	uint8_t crc = 0;
	for (int i = 0; i < nlinks_; i++) {
		Link &L = links_[i];
		pushByte(L, FRAME_SYNC0);
		pushByte(L, FRAME_SYNC1);
		pushByte(L, (uint8_t)type);
		pushByte(L, (uint8_t)(len & 0xFF));
		pushByte(L, (uint8_t)(len >> 8));
		for (uint16_t k = 0; k < len; k++) pushByte(L, p[k]);
		if (i == 0) { // CRC is the same for every link; compute once
			crc = crc8_update(0, (uint8_t)type);
			crc = crc8_update(crc, (uint8_t)(len & 0xFF));
			crc = crc8_update(crc, (uint8_t)(len >> 8));
			for (uint16_t k = 0; k < len; k++) crc = crc8_update(crc, p[k]);
		}
		pushByte(L, crc);
		startTx(L);
	}
}

static void vbuild(char *buf, int bufsz, const char *fmt, va_list ap, int &n) {
	n = vsnprintf(buf, bufsz, fmt, ap);
	if (n < 0) n = 0;
	if (n > bufsz) n = bufsz;
}
void UART_communication::vlog(LogLevel lvl, MsgType type, const char *fmt, va_list ap) {
	if ((uint8_t)lvl > (uint8_t)level_) return;
	char buf[200]; int n; vbuild(buf, sizeof(buf), fmt, ap, n);
	send(type, buf, (uint16_t)n);
}
void UART_communication::errorf (const char *f, ...) { va_list a; va_start(a,f); vlog(LogLevel::Error, MsgType::Debug, f, a); va_end(a); }
void UART_communication::warnf  (const char *f, ...) { va_list a; va_start(a,f); vlog(LogLevel::Warn,  MsgType::Debug, f, a); va_end(a); }
void UART_communication::infof  (const char *f, ...) { va_list a; va_start(a,f); vlog(LogLevel::Info,  MsgType::Debug, f, a); va_end(a); }
void UART_communication::debugf (const char *f, ...) { va_list a; va_start(a,f); vlog(LogLevel::Debug, MsgType::Debug, f, a); va_end(a); }
void UART_communication::tracef (const char *f, ...) { va_list a; va_start(a,f); vlog(LogLevel::Trace, MsgType::Debug, f, a); va_end(a); }
void UART_communication::initf  (const char *f, ...) { va_list a; va_start(a,f); vlog(LogLevel::Info,  MsgType::Init,  f, a); va_end(a); }
void UART_communication::statusf(const char *f, ...) { va_list a; va_start(a,f); vlog(LogLevel::Debug, MsgType::LogStatus, f, a); va_end(a); }

uint32_t UART_communication::txDropped() const {
	uint32_t d = 0;
	for (int i = 0; i < nlinks_; i++) d += links_[i].dropped;
	return d;
}

// RX frame parser (one byte at a time). On a CRC-valid frame -> handler.
void UART_communication::rxByte(Link &L, uint8_t b) {
	switch (L.rstate) {
		case 0: if (b == FRAME_SYNC0) L.rstate = 1; break;
		case 1: L.rstate = (b == FRAME_SYNC1) ? 2 : (b == FRAME_SYNC0 ? 1 : 0); break;
		case 2: L.rtype = b; L.rcrc = crc8_update(0, b); L.rstate = 3; break;
		case 3: L.rlen = b; L.rcrc = crc8_update(L.rcrc, b); L.rstate = 4; break;
		case 4:
			L.rlen |= (uint16_t)b << 8; L.rcrc = crc8_update(L.rcrc, b); L.ridx = 0;
			if (L.rlen > RX_MAX) L.rstate = 0;             // too big -> resync
			else L.rstate = (L.rlen == 0) ? 6 : 5;
			break;
		case 5:
			L.rbuf[L.ridx++] = b; L.rcrc = crc8_update(L.rcrc, b);
			if (L.ridx >= L.rlen) L.rstate = 6;
			break;
		case 6:
			if (b == L.rcrc && handler_) handler_((MsgType)L.rtype, L.rbuf, L.rlen, hctx_);
			L.rstate = 0;
			break;
	}
}

void UART_communication::onIRQ(UART_HandleTypeDef *huart) {
	int idx = -1;
	for (int i = 0; i < nlinks_; i++) if (links_[i].huart->Instance == huart->Instance) { idx = i; break; }
	if (idx < 0) return;
	Link &L = links_[idx];

	// RX: a byte is available.
	if (__HAL_UART_GET_IT_SOURCE(huart, UART_IT_RXNE) && __HAL_UART_GET_FLAG(huart, UART_FLAG_RXNE)) {
		uint8_t b = (uint8_t)(huart->Instance->DR & 0xFF); // clears RXNE
		rxByte(L, b);
	}
	// Clear a possible overrun so RX keeps working.
	if (__HAL_UART_GET_FLAG(huart, UART_FLAG_ORE)) {
		volatile uint32_t tmp = huart->Instance->SR; (void)tmp; (void)huart->Instance->DR;
	}
	// TX: ready for the next byte.
	if (__HAL_UART_GET_IT_SOURCE(huart, UART_IT_TXE) && __HAL_UART_GET_FLAG(huart, UART_FLAG_TXE)) {
		if (L.head == L.tail) {
			__HAL_UART_DISABLE_IT(huart, UART_IT_TXE);
		} else {
			huart->Instance->DR = L.tx[L.tail];
			L.tail = (uint16_t)((L.tail + 1) & TX_MASK);
		}
	}
}

// ---- ISR entry points ------------------------------------------------------
extern "C" {
extern UART_HandleTypeDef huart1;

// Generic entry so additional UART handlers (e.g. USART6) can route here from it.c.
void uartCommOnIrq(UART_HandleTypeDef *huart) { if (s_self) s_self->onIRQ(huart); }

void USART1_IRQHandler(void) { if (s_self) s_self->onIRQ(&huart1); }
} // extern "C"
