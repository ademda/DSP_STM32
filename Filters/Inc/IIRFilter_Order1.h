/*
 * IIRFilter_Order1.h
 *
 *  Created on: Oct 20, 2025
 *      Author: dalya
 */

#ifndef INC_IIRFILTER_ORDER1_H_
#define INC_IIRFILTER_ORDER1_H_

typedef struct {
	float alpha;
	float y_out;
} IIR_Order1_Filter_t;

void IIRFilter_Order1_Init(IIR_Order1_Filter_t* filter, float alpha);
float IIRFilter_Order1_Updrate(IIR_Order1_Filter_t* filter, float input);

#endif /* INC_IIRFILTER_ORDER1_H_ */
