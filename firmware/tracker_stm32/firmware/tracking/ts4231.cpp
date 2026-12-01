/*
 * ts4231.cpp
 *
 *  See ts4231.h for an overview. The bring-up bus sequence (waitForLight,
 *  configDevice, writeConfig, readConfig, checkBus, goToWatch, goToSleep) is a
 *  faithful port of the Triad Semiconductor reference library (C) 2017, with the
 *  Arduino pin/delay primitives replaced by STM32 HAL equivalents. The watch-mode
 *  capture path (both-edge input capture + ring buffer + ISR dispatch) is new.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#include "ts4231.h"

// --- Bus bring-up timing (microseconds), per the Triad reference library -----
static constexpr uint32_t BUS_DRV_DLY    = 1;   // between bus level changes
static constexpr uint32_t BUS_CHECK_DLY  = 500; // settle time inside checkBus()
static constexpr uint32_t SLEEP_RECOVERY = 100; // analog wake-up after SLEEP

// ============================================================================
//  Microsecond delay via the Cortex-M4 DWT cycle counter
// ============================================================================
static bool s_dwt_ready = false;

static void dwt_init() {
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	s_dwt_ready = true;
}

static inline void delay_us(uint32_t us) {
	if (!s_dwt_ready) dwt_init();
	const uint32_t start = DWT->CYCCNT;
	const uint32_t ticks = us * (SystemCoreClock / 1000000UL);
	while ((DWT->CYCCNT - start) < ticks) { /* spin */ }
}

// ============================================================================
//  GPIO helpers
// ============================================================================
static void gpio_mode(GPIO_TypeDef *port, uint16_t pin, uint32_t mode, uint8_t af = 0) {
	GPIO_InitTypeDef g = {0};
	g.Pin       = pin;
	g.Mode      = mode;
	g.Pull      = GPIO_NOPULL;            // TS4231 requires floating E/D lines
	g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
	g.Alternate = af;
	HAL_GPIO_Init(port, &g);
}

// ============================================================================
//  Static registry for ISR dispatch
// ============================================================================
TS4231 *TS4231::s_instances[8] = {0};
uint8_t TS4231::s_count = 0;

void TS4231::registerInstance() {
	for (uint8_t i = 0; i < s_count; i++)
		if (s_instances[i] == this) return; // already registered
	if (s_count < (uint8_t)(sizeof(s_instances) / sizeof(s_instances[0])))
		s_instances[s_count++] = this;
}

// ============================================================================
//  Per-pin bit-bang primitives
// ============================================================================
void TS4231::e_input()           { gpio_mode(config.E_GPIOx, config.E_Pin, GPIO_MODE_INPUT); }
void TS4231::e_output()          { gpio_mode(config.E_GPIOx, config.E_Pin, GPIO_MODE_OUTPUT_PP); }
void TS4231::e_write(bool level) { HAL_GPIO_WritePin(config.E_GPIOx, config.E_Pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET); }
bool TS4231::e_read()            { return HAL_GPIO_ReadPin(config.E_GPIOx, config.E_Pin) == GPIO_PIN_SET; }

void TS4231::d_input()           { gpio_mode(config.D_GPIOx, config.D_Pin, GPIO_MODE_INPUT); }
void TS4231::d_output()          { gpio_mode(config.D_GPIOx, config.D_Pin, GPIO_MODE_OUTPUT_PP); }
void TS4231::d_write(bool level) { HAL_GPIO_WritePin(config.D_GPIOx, config.D_Pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET); }
bool TS4231::d_read()            { return HAL_GPIO_ReadPin(config.D_GPIOx, config.D_Pin) == GPIO_PIN_SET; }

void TS4231::e_to_capture() {
	gpio_mode(config.E_GPIOx, config.E_Pin, GPIO_MODE_AF_PP, config.E_AF);
}

// ============================================================================
//  Setup
// ============================================================================
void TS4231::init(const TS4231_config_t &cfg) {
	config = cfg;
	configured_ = false;
	capturing_  = false;
	bringup_ = Bringup::WaitLight;
	last_attempt_ = 0;
	last_status_  = BUS_FAIL;
	head_ = tail_ = 0;
	dropped_ = 0;
	if (!s_dwt_ready) dwt_init();
	registerInstance();
	// Park both bus lines as floating inputs (datasheet/Triad requirement).
	e_input();
	d_input();
}

// ============================================================================
//  Bring-up: wait for first light detection (D rises then falls)
// ============================================================================
bool TS4231::waitForLight(uint32_t timeout_ms) {
	if (checkBus() != S0_STATE)
		return true; // not in S0 -> light has already been detected

	const uint32_t t0 = HAL_GetTick();
	while (true) {
		if (d_read()) {                       // light started
			while (true) {
				if (!d_read())     return true;  // light ended -> done
				if (HAL_GetTick() - t0 > timeout_ms) return false;
			}
		}
		if (HAL_GetTick() - t0 > timeout_ms)  return false;
	}
}

// ============================================================================
//  Bring-up: configure -> verify -> Watch
// ============================================================================
TS4231::Status TS4231::configDevice(uint16_t config_val) {
	configured_ = false;

	d_input();
	e_input();
	d_write(false);
	e_write(false);
	e_output();
	delay_us(BUS_DRV_DLY);
	e_write(true);   delay_us(BUS_DRV_DLY);
	e_write(false);  delay_us(BUS_DRV_DLY);
	e_write(true);   delay_us(BUS_DRV_DLY);
	d_output();      delay_us(BUS_DRV_DLY);
	d_write(true);   delay_us(BUS_DRV_DLY);
	e_input();
	d_input();

	last_bus_ = checkBus();
	if (last_bus_ != S3_STATE)
		return BUS_FAIL;

	writeConfig(config_val);
	if (readConfig() != config_val){
		return VERIFY_FAIL;
	}


	configured_ = true;
	return goToWatch() ? CONFIG_PASS : WATCH_FAIL;
}

void TS4231::writeConfig(uint16_t config_val) {
	e_write(true);
	d_write(true);
	e_output();
	d_output();
	delay_us(BUS_DRV_DLY);
	d_write(false);  delay_us(BUS_DRV_DLY);
	e_write(false);  delay_us(BUS_DRV_DLY);
	for (uint8_t i = 0; i < 15; i++) {
		config_val = config_val << 1;
		d_write((config_val & 0x8000) != 0);
		delay_us(BUS_DRV_DLY);
		e_write(true);   delay_us(BUS_DRV_DLY);
		e_write(false);  delay_us(BUS_DRV_DLY);
	}
	d_write(false);  delay_us(BUS_DRV_DLY);
	e_write(true);   delay_us(BUS_DRV_DLY);
	d_write(true);   delay_us(BUS_DRV_DLY);
	e_input();
	d_input();
}

uint16_t TS4231::readConfig() {
	uint16_t readback = 0;
	e_write(true);
	d_write(true);
	e_output();
	d_output();
	delay_us(BUS_DRV_DLY);
	d_write(false);  delay_us(BUS_DRV_DLY);
	e_write(false);  delay_us(BUS_DRV_DLY);
	d_write(true);   delay_us(BUS_DRV_DLY);
	e_write(true);   delay_us(BUS_DRV_DLY);
	d_input();       delay_us(BUS_DRV_DLY);
	e_write(false);  delay_us(BUS_DRV_DLY);
	for (uint8_t i = 0; i < 14; i++) {
		e_write(true);   delay_us(BUS_DRV_DLY);
		readback = (uint16_t)((readback << 1) | (d_read() ? 1 : 0));
		e_write(false);  delay_us(BUS_DRV_DLY);
	}
	d_write(false);
	d_output();      delay_us(BUS_DRV_DLY);
	e_write(true);   delay_us(BUS_DRV_DLY);
	d_write(true);   delay_us(BUS_DRV_DLY);
	e_input();
	d_input();
	return readback;
}

// ============================================================================
//  Bus state read-back (3-sample majority vote: light detection is async)
// ============================================================================
TS4231::BusState TS4231::checkBus() {
	uint8_t s0 = 0, sleep = 0, watch = 0, s3 = 0;
	for (uint8_t i = 0; i < 3; i++) {
		bool e = e_read();
		bool d = d_read();
		if (d) { if (e) s3++;    else sleep++; }
		else   { if (e) watch++; else s0++;    }
		delay_us(BUS_CHECK_DLY);
	}
	if (sleep >= 2) return SLEEP_STATE;
	if (watch >= 2) return WATCH_STATE;
	if (s3    >= 2) return S3_STATE;
	if (s0    >= 2) return S0_STATE;
	return UNKNOWN_STATE;
}

bool TS4231::goToWatch() {
	if (!configured_) return false;
	switch (checkBus()) {
		case SLEEP_STATE:
			d_write(true);  d_output();
			e_write(false); e_output();
			d_write(false); d_input();
			e_write(true);  e_input();
			delay_us(SLEEP_RECOVERY);
			return checkBus() == WATCH_STATE;
		case WATCH_STATE:
			return true;
		case S3_STATE:
			e_write(true);  e_output();
			d_write(true);  d_output();
			e_write(false);
			d_write(false); d_input();
			e_write(true);  e_input();
			delay_us(SLEEP_RECOVERY);
			return checkBus() == WATCH_STATE;
		default:
			return false;
	}
}

bool TS4231::goToSleep() {
	if (!configured_) return false;
	switch (checkBus()) {
		case SLEEP_STATE:
			return true;
		case WATCH_STATE:
			e_write(false);
			e_output();
			delay_us(BUS_DRV_DLY);
			e_input();
			delay_us(BUS_DRV_DLY);
			return checkBus() == SLEEP_STATE;
		default:
			return false;
	}
}

// ============================================================================
//  Non-blocking bring-up state machine
// ============================================================================
static constexpr uint32_t CONFIG_RETRY_MS = 100; // how often to retry config

void TS4231::poll() {
	if (bringup_ == Bringup::Watching)
		return; // already up; envelope edges arrive via the capture ISR

	// Retry the bounded (~3 ms) configure/verify/watch handshake on a timer.
	// configDevice() fails fast with BUS_FAIL until the TS4231 has detected IR
	// light, then succeeds -- so this single call both waits for light and
	// configures, without relying on catching the brief D-line light pulse.
	const uint32_t now = HAL_GetTick();
	if (now - last_attempt_ < CONFIG_RETRY_MS)
		return;
	last_attempt_ = now;

	last_status_ = configDevice();
	if (last_status_ == CONFIG_PASS) {
		startCapture();
		bringup_ = Bringup::Watching;
	}
}

// ============================================================================
//  Watch-mode capture: E -> both-edge input capture
// ============================================================================
void TS4231::startCapture() {
	// Route E to its timer alternate function.
	e_to_capture();

	// Reconfigure the channel for BOTH edges (MX_TIMx_Init set rising only).
	TIM_IC_InitTypeDef ic = {0};
	ic.ICPolarity  = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
	ic.ICSelection = TIM_ICSELECTION_DIRECTTI;
	ic.ICPrescaler = TIM_ICPSC_DIV1;
	ic.ICFilter    = 0;
	HAL_TIM_IC_ConfigChannel(config.htim, &ic, config.channel);

	// Enable the timer's global interrupt (idempotent across shared timers).
	IRQn_Type irq = (config.htim->Instance == TIM5) ? TIM5_IRQn : TIM2_IRQn;
	HAL_NVIC_SetPriority(irq, 5, 0);
	HAL_NVIC_EnableIRQ(irq);

	HAL_TIM_IC_Start_IT(config.htim, config.channel);
	capturing_ = true;
}

void TS4231::stopCapture() {
	HAL_TIM_IC_Stop_IT(config.htim, config.channel);
	// HAL stops the COUNTER once the last channel of this timer is stopped. The
	// counters are the free-running timebase (MsgSweep maps TIM5 to TIM2 time with
	// a fixed offset), so keep them running.
	__HAL_TIM_ENABLE(config.htim);
	capturing_ = false;
}

// ============================================================================
//  Ring buffer
// ============================================================================
void TS4231::onCapture(uint32_t timestamp) {
	uint16_t next = (uint16_t)((head_ + 1) & BUF_MASK);
	if (next == tail_) {           // full -> drop oldest-most-recent edge
		dropped_++;
		return;
	}
	buf_[head_] = timestamp;
	head_ = next;
}

uint16_t TS4231::edgesAvailable() const {
	return (uint16_t)((head_ - tail_) & BUF_MASK);
}

bool TS4231::popEdge(uint32_t &timestamp) {
	if (head_ == tail_) return false; // empty
	timestamp = buf_[tail_];
	tail_ = (uint16_t)((tail_ + 1) & BUF_MASK);
	return true;
}

// ============================================================================
//  ISR dispatch: route a capture event to the owning instance
// ============================================================================
static volatile uint32_t s_raw_captures = 0;
uint32_t TS4231::rawCaptures() { return s_raw_captures; }

uint32_t TS4231::measureDelayMs() {
	uint32_t t0 = HAL_GetTick();
	delay_us(10000); // 10 ms worth of DWT-based microsecond delay
	return HAL_GetTick() - t0;
}

bool TS4231::envLevel() const {
	return HAL_GPIO_ReadPin(config.E_GPIOx, config.E_Pin) == GPIO_PIN_SET;
}

void TS4231::dispatchCapture(TIM_HandleTypeDef *htim) {
	s_raw_captures++;
	uint32_t ch;
	switch (htim->Channel) {
		case HAL_TIM_ACTIVE_CHANNEL_1: ch = TIM_CHANNEL_1; break;
		case HAL_TIM_ACTIVE_CHANNEL_2: ch = TIM_CHANNEL_2; break;
		case HAL_TIM_ACTIVE_CHANNEL_3: ch = TIM_CHANNEL_3; break;
		case HAL_TIM_ACTIVE_CHANNEL_4: ch = TIM_CHANNEL_4; break;
		default: return;
	}
	for (uint8_t i = 0; i < s_count; i++) {
		TS4231 *dev = s_instances[i];
		if (dev->config.htim->Instance == htim->Instance && dev->config.channel == ch) {
			dev->onCapture(HAL_TIM_ReadCapturedValue(htim, ch));
			return;
		}
	}
}

// HAL weak callback override: every input-capture event lands here.
extern "C" void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
	TS4231::dispatchCapture(htim);
}
