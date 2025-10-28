/*
 * IIRFilter_Order1.c
 *
 *  Created on: Oct 20, 2025
 *      Author: dalya
 */

#include "IIRFilter_Order1.h"

void IIRFilter_Order1_Init(IIR_Order1_Filter_t* filter, float alpha){
	if (alpha> 1){
		filter->alpha = 1;
	}
	else if (alpha<0){
		filter->alpha = 0;
	}
	else {
		filter->alpha = alpha;
	}
	filter->y_out = 0.0;
}

float IIRFilter_Order1_Updrate(IIR_Order1_Filter_t* filter, float input){
	filter->y_out = (filter->y_out * filter->alpha) + (input *  (1 - filter->alpha));
	return filter->y_out;
}
