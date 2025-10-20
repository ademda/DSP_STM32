/*
 * FIRFilter.h
 *
 *  Created on: Oct 16, 2025
 *      Author: dalya
 */

#ifndef INC_FIRFILTER_H_
#define INC_FIRFILTER_H_

#include <stdint.h>

#define FIR_FILTER_LENGHT 16

typedef struct {
	float buf[FIR_FILTER_LENGHT];
	uint8_t bufIndex;
	float out;
}FIRFilter;

void FIRFilter_Init(FIRFilter *fir);
float FIRFilter_Update(FIRFilter *fir, float input);

#endif /* INC_FIRFILTER_H_ */
