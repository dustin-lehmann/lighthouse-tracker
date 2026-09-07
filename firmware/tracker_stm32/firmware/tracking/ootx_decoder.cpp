/*
 * ootx_decoder.cpp
 *
 *  See ootx_decoder.h.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#include "ootx_decoder.h"

// Standard CRC-32 (poly 0x04C11DB7 reflected = 0xEDB88320, init/xorout 0xFFFFFFFF).
static uint32_t crc32(const uint8_t *data, uint32_t n) {
	uint32_t crc = 0xFFFFFFFFu;
	for (uint32_t i = 0; i < n; i++) {
		crc ^= data[i];
		for (int k = 0; k < 8; k++)
			crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1)));
	}
	return ~crc;
}

void OOTXDecoder::reset() {
	in_frame_ = false;
	zeros_ = 0;
	gp_ = 0;
	cur_ = 0;
	byte_bits_ = 0;
	nlen_ = 0;
	have_length_ = false;
	length_ = 0;
	need_ = 0;
	nbytes_ = 0;
	// keep last results/counters across resets
}

OOTXDecoder::Result OOTXDecoder::addBit(uint8_t bit) {
	bit &= 1;

	// ---- hunt for the preamble: >= 17 zeros followed by a 1 ----------------
	if (!in_frame_) {
		if (bit == 0) {
			zeros_++;
		} else {
			if (zeros_ >= 17) {            // preamble found; data begins next bit
				in_frame_   = true;
				gp_ = 0; cur_ = 0; byte_bits_ = 0;
				nlen_ = 0; have_length_ = false;
				nbytes_ = 0;
				preambles_++;
			}
			zeros_ = 0;
		}
		return Result::None;
	}

	// ---- in frame: 16 data bits then 1 sync bit (=1), repeating ------------
	if (gp_ == 16) {                       // this bit is the sync bit -> drop
		gp_ = 0;
		return Result::None;
	}

	cur_ = (uint8_t)((cur_ << 1) | bit);   // MSB first
	byte_bits_++;
	gp_++;
	if (byte_bits_ < 8)
		return Result::None;

	// completed one byte
	const uint8_t b = cur_;
	cur_ = 0;
	byte_bits_ = 0;

	if (!have_length_) {
		lenbytes_[nlen_++] = b;
		if (nlen_ == 2) {
			length_ = (uint16_t)(lenbytes_[0] | (lenbytes_[1] << 8)); // little-endian
			last_raw_len_ = length_;
			if (length_ == 0 || length_ > 60) { // implausible -> resync
				len_rejects_++;
				in_frame_ = false; zeros_ = 0;
				return Result::None;
			}
			const uint16_t padded = (uint16_t)(length_ + (length_ & 1));
			need_ = (uint16_t)(padded + 4); // + CRC32
			nbytes_ = 0;
			have_length_ = true;
		}
		return Result::None;
	}

	if (nbytes_ < BUF_MAX)
		buf_[nbytes_++] = b;

	if (nbytes_ >= need_) {
		Result r = finishFrame();
		in_frame_ = false; zeros_ = 0;
		return r;
	}
	return Result::None;
}

OOTXDecoder::Result OOTXDecoder::finishFrame() {
	const uint16_t padded = (uint16_t)(length_ + (length_ & 1));
	rx_crc_ = (uint32_t)buf_[padded] | ((uint32_t)buf_[padded + 1] << 8) |
	          ((uint32_t)buf_[padded + 2] << 16) | ((uint32_t)buf_[padded + 3] << 24);
	calc_crc_ = crc32(buf_, length_);

	if (calc_crc_ != rx_crc_) {
		crc_errors_++;
		return Result::FrameBad;
	}

	frames_++;
	valid_      = true;
	fw_version_ = (uint16_t)(buf_[0] | (buf_[1] << 8));
	base_id_    = (uint32_t)buf_[2] | ((uint32_t)buf_[3] << 8) |
	              ((uint32_t)buf_[4] << 16) | ((uint32_t)buf_[5] << 24);
	return Result::FrameOK;
}
