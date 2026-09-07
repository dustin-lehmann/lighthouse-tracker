/*
 * firmware_c.h
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#ifndef FIRMWARE_FIRMWARE_C_H_
#define FIRMWARE_FIRMWARE_C_H_

#ifdef __cplusplus
extern "C" {
#endif

// Entry point called from main.c (C). Defined in firmware.cpp (C++); the
// extern "C" guard gives it C linkage so the call resolves at link time.
void firmware();

#ifdef __cplusplus
}
#endif

#endif /* FIRMWARE_FIRMWARE_C_H_ */
