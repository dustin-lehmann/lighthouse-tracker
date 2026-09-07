/*
 * ootx_decoder.h
 *
 *  OOTX (Omnidirectional Optical Transmitter eXtension) decoder for one base
 *  station. Fed one data bit per sync pulse (the 'data' bit decoded from the
 *  sync pulse width), it reassembles the base station's info frame:
 *
 *    [preamble: >=17 zero bits + a 1]
 *    [16-bit length word][sync '1']
 *    [16-bit data word][sync '1'] ...        (payload, padded to even bytes)
 *    [32-bit CRC32 = 2 words]
 *
 *  Bits are taken MSB-first into bytes; multi-byte fields are little-endian; a
 *  single sync bit (always 1) follows every 16 data bits and is discarded. A
 *  full V1 frame (~37 payload+CRC bytes) takes ~3 s at 120 sync/s, so decoded
 *  base info appears every few seconds.
 *
 *  Byte/bit order is validated by the CRC32 -- finishFrame() exposes the raw
 *  buffer + received/computed CRC so a mismatch can be diagnosed.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#ifndef FIRMWARE_TRACKING_OOTX_DECODER_H_
#define FIRMWARE_TRACKING_OOTX_DECODER_H_

#include <stdint.h>

class OOTXDecoder {
public:
	enum class Result : uint8_t { None, FrameOK, FrameBad };

	void   reset();
	Result addBit(uint8_t bit);   // feed one OOTX bit; see Result

	// --- after a frame (OK or Bad) ---
	uint16_t        length()   const { return length_; }
	const uint8_t  *payload()  const { return buf_; }
	uint32_t        rxCrc()    const { return rx_crc_; }
	uint32_t        calcCrc()  const { return calc_crc_; }

	// --- valid after a CRC-OK frame ---
	bool     valid()      const { return valid_; }
	uint16_t fwVersion()  const { return fw_version_; }
	uint32_t baseId()     const { return base_id_; }

	// --- counters / diagnostics ---
	uint32_t frames()    const { return frames_; }     // CRC-OK frames
	uint32_t crcErrors() const { return crc_errors_; } // CRC-failed frames
	uint32_t preambles() const { return preambles_; }  // preambles detected
	uint32_t lenRejects() const { return len_rejects_; } // length-word rejections
	uint16_t lastRawLen() const { return last_raw_len_; } // last length word read

private:
	Result finishFrame();

	static constexpr int BUF_MAX = 128;

	// preamble / framing state
	bool     in_frame_   = false;
	uint32_t zeros_      = 0;
	uint8_t  gp_         = 0;   // data-bit position within a 16+1 group (0..16)
	uint8_t  cur_        = 0;   // byte being assembled (MSB first)
	uint8_t  byte_bits_  = 0;   // bits in cur_ (0..8)

	// length / payload collection
	uint8_t  lenbytes_[2] = { 0, 0 };
	uint8_t  nlen_        = 0;
	bool     have_length_ = false;
	uint16_t length_      = 0;
	uint16_t need_        = 0;  // payload(padded) + 4 CRC bytes
	uint8_t  buf_[BUF_MAX];
	uint16_t nbytes_      = 0;

	// results
	uint32_t rx_crc_     = 0;
	uint32_t calc_crc_   = 0;
	bool     valid_      = false;
	uint16_t fw_version_ = 0;
	uint32_t base_id_    = 0;
	uint32_t frames_     = 0;
	uint32_t crc_errors_ = 0;
	uint32_t preambles_  = 0;
	uint32_t len_rejects_ = 0;
	uint16_t last_raw_len_ = 0;
};

#endif /* FIRMWARE_TRACKING_OOTX_DECODER_H_ */
