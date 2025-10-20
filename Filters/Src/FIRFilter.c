/*
 * FIRFilter.c
 *
 *  Created on: Oct 16, 2025
 *      Author: dalya
 */

#include "FIRFilter.h"

static float FIR_IMPLUSE_RESPONSE[FIR_FILTER_LENGHT] = {-0.0032906f, -0.0052635f, -0.0068111f, 0.0000000f, 0.0254209f, 0.0724719f, 0.1311260f, 0.1805961f, 0.2000000f, 0.1805961f, 0.1311260f, 0.0724719f, 0.0254209f, 0.0000000f, -0.0068111f, -0.0052635f};

void FIRFilter_Init(FIRFilter *fir){
	for (uint8_t i=0; i <FIR_FILTER_LENGHT; i++){
		fir->buf[i] = 0;
	}

	fir->bufIndex = 0;
	fir->out = 0;
}

float FIRFilter_Update(FIRFilter *fir, float input){
	fir->buf[fir->bufIndex] = input;
	fir->bufIndex++;
	if (fir->bufIndex == FIR_FILTER_LENGHT){
		fir->bufIndex = 0;
	}

	fir->out = 0;

	uint8_t sumIndex = fir->bufIndex;
	for (uint8_t i=0; i<FIR_FILTER_LENGHT; i++){
		if (sumIndex>0){
			sumIndex--;
		}
		else{
			sumIndex = FIR_FILTER_LENGHT - 1;
		}
		fir->out += fir->buf[sumIndex] * FIR_IMPLUSE_RESPONSE[i];
	}
	return fir->out;
}
