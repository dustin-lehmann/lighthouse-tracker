/*
 * ts4231.h
 *
 *  Driver for the Triad Semiconductor TS4231 Light-to-Digital converter
 *  (HTC Vive / SteamVR Lighthouse photodiode front-end).
 *
 *  Responsibilities of this layer (one instance per sensor):
 *    1) Power-up bring-up: drive the TS4231 from its UNCONFIGURED state into
 *       WATCH mode using the two-wire E/D bus (bit-banged as GPIO).
 *    2) After configuration, reconfigure the E (envelope) pin from GPIO to its
 *       timer input-capture alternate function and timestamp BOTH edges.
 *    3) Expose the raw, timestamped envelope edges to the decode layer via a
 *       lock-free single-producer/single-consumer ring buffer.
 *
 *  Pulse classification (sync vs sweep), angle extraction and OOTX decoding are
 *  intentionally NOT done here -- they belong to the LighthouseSensor layer.
 *
 *  The bring-up bus protocol is a port of the reference library:
 *      Copyright (C) 2017 Triad Semiconductor  (author: John Seibel)
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#ifndef FIRMWARE_TRACKING_TS4231_H_
#define FIRMWARE_TRACKING_TS4231_H_

#include "stm32f4xx_hal.h"
#include <stdint.h>

// Default configuration value written to every TS4231 (Triad "magic" word).
#define TS4231_CFG_WORD 0x392B

struct TS4231_config_t {
	// --- E pin (Envelope / CFGCLK) -------------------------------------------
	// Used as a GPIO clock line during bring-up, then as a timer input-capture
	// channel during Watch mode. Both the timer handle/channel AND the raw GPIO
	// location + alternate-function number are required.
	TIM_HandleTypeDef *htim;     // timer the E pin's channel belongs to
	uint32_t           channel;  // TIM_CHANNEL_1 .. TIM_CHANNEL_4
	GPIO_TypeDef      *E_GPIOx;
	uint16_t           E_Pin;
	uint8_t            E_AF;      // GPIO_AFx_TIMy for input-capture mode

	// --- D pin (Data / CFGDATA) ----------------------------------------------
	// Bidirectional GPIO during bring-up; idle input during Watch (V1 unused).
	GPIO_TypeDef      *D_GPIOx;
	uint16_t           D_Pin;
};

class TS4231 {
public:
	// Return codes for configDevice(), mirroring the Triad reference library.
	enum Status : uint8_t {
		CONFIG_PASS = 0, // configured and successfully entered Watch mode
		BUS_FAIL,        // bus never reached the expected S3 config state
		VERIFY_FAIL,     // config readback did not match what was written
		WATCH_FAIL       // configured but failed to enter Watch mode
	};

	// Decoded two-wire bus state (see datasheet Fig. 5 / Triad checkBus()).
	enum BusState : uint8_t {
		S0_STATE = 0,    // E=0 D=0  unconfigured, no light
		SLEEP_STATE,     // E=0 D=1  configured, sleeping
		WATCH_STATE,     // E=1 D=0  configured, watching for light
		S3_STATE,        // E=1 D=1  config-mode handshake state
		UNKNOWN_STATE
	};

	// Non-blocking bring-up state machine (see poll()).
	enum class Bringup : uint8_t {
		WaitLight,   // not yet configured; retrying configDevice() on a timer
		Watching     // configured and capturing envelope edges
	};

	TS4231() = default;

	// Store pin configuration and park both bus lines as floating inputs.
	void init(const TS4231_config_t &config);

	// ---- Bring-up (E/D driven as bit-banged GPIO) ---------------------------
	// Optional: block until the photodiode reports light (D rises then falls),
	// or until timeout. Returns true if light was seen (or already past S0).
	bool waitForLight(uint32_t timeout_ms);

	// Run the full configure -> verify -> Watch sequence. See Status.
	Status configDevice(uint16_t config_val = TS4231_CFG_WORD);

	bool     goToWatch();
	bool     goToSleep();
	BusState checkBus();

	// ---- Non-blocking bring-up + status (for a cooperative main loop) --------
	// Call every loop iteration. Drives the sensor from WaitLight -> Configuring
	// -> Watching without blocking (the only bounded work is the ~3 ms config
	// handshake, which runs once light is detected). Never busy-waits on light,
	// so the caller stays free to blink an LED / emit "not tracked" status.
	void    poll();
	Bringup bringupState() const { return bringup_; }
	bool    isWatching()    const { return bringup_ == Bringup::Watching; }
	Status   lastStatus()   const { return last_status_; } // result of last config attempt
	BusState lastBusState() const { return last_bus_; }    // checkBus() seen in last attempt

	// Self-test: returns how many ms delay_us(10000) actually took (~10 expected).
	// If it returns ~0, the DWT microsecond delay is not working.
	static uint32_t measureDelayMs();

	// ---- Watch mode (E -> timer input capture, both edges) ------------------
	void startCapture(); // switch E to AF, enable NVIC, start both-edge IC IT
	void stopCapture();

	// ---- Raw edge access for the decode layer (consumer side) ---------------
	uint16_t edgesAvailable() const;
	bool     popEdge(uint32_t &timestamp); // false if empty
	uint32_t droppedEdges() const { return dropped_; }
	bool     isConfigured()  const { return configured_; }
	bool     isCapturing()   const { return capturing_; }

	// ---- ISR plumbing -------------------------------------------------------
	// Call from HAL_TIM_IC_CaptureCallback(); routes the capture to the right
	// instance by (timer, channel). A default override is provided in the .cpp.
	static void dispatchCapture(TIM_HandleTypeDef *htim);

	// ---- Diagnostics --------------------------------------------------------
	// Total capture interrupts dispatched across ALL sensors (proves the ISR
	// path is alive even before per-channel matching).
	static uint32_t rawCaptures();
	// Live logic level of the E (envelope) pin; works in both GPIO and AF mode.
	bool envLevel() const;

	TS4231_config_t config{};

private:
	// Bus bit-bang primitives (E/D as GPIO).
	void e_input();
	void e_output();
	void e_write(bool level);
	bool e_read();
	void d_input();
	void d_output();
	void d_write(bool level);
	bool d_read();
	void e_to_capture(); // switch E pin to timer alternate function

	void     writeConfig(uint16_t config_val);
	uint16_t readConfig();

	// Producer side (ISR): push one captured timestamp.
	void onCapture(uint32_t timestamp);

	void registerInstance();

	volatile bool configured_ = false;
	bool          capturing_  = false;

	// Non-blocking bring-up FSM state.
	Bringup  bringup_      = Bringup::WaitLight;
	uint32_t last_attempt_ = 0;            // HAL_GetTick() of last config attempt
	Status   last_status_  = BUS_FAIL;     // result of last config attempt
	BusState last_bus_     = UNKNOWN_STATE; // checkBus() seen in last config attempt

	// Single-producer (ISR) / single-consumer (decoder) ring buffer.
	static constexpr uint16_t BUF_SIZE = 256;        // must be a power of two
	static constexpr uint16_t BUF_MASK = BUF_SIZE - 1;
	volatile uint32_t buf_[BUF_SIZE];
	volatile uint16_t head_ = 0;   // written by ISR
	volatile uint16_t tail_ = 0;   // written by consumer
	volatile uint32_t dropped_ = 0;

	// Registry for ISR dispatch (max 8 sensors).
	static TS4231 *s_instances[8];
	static uint8_t s_count;
};

#endif /* FIRMWARE_TRACKING_TS4231_H_ */
