/*
 * IIRFilter_Moving_Avg.h
 *
 *  Created on: Oct 20, 2025
 *      Author: dalya
 */

#ifndef INC_IIRFILTER_MOVING_AVG_H_
#define INC_IIRFILTER_MOVING_AVG_H_

#include <stdint.h>

#define WINDOW_LENGTH 50

typedef struct {
	float out_buf[WINDOW_LENGTH];
	int buf_index;
	float out;
	float sum;
} IIRFilter_Mov_Avg_t;

void IIRFilter_Mov_Avg_Init(IIRFilter_Mov_Avg_t* mov_avg_filter);

float IIRFilter_Mov_Avg_Update(IIRFilter_Mov_Avg_t* mov_avg_filter, float input);

#endif /* INC_IIRFILTER_MOVING_AVG_H_ */
