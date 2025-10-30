/*
 * IIRFilter_Moving_Avg.c
 *
 *  Created on: Oct 20, 2025
 *      Author: dalya
 */
#include "FIRFilter_Moving_Avg.h"

void IIRFilter_Mov_Avg_Init(IIRFilter_Mov_Avg_t* mov_avg_filter){
	for (uint8_t i=0;i< WINDOW_LENGTH;i++){
		mov_avg_filter->out_buf[i] = 0;
	}
	mov_avg_filter->buf_index = 0;
	mov_avg_filter->out = 0;
}

float IIRFilter_Mov_Avg_Update(IIRFilter_Mov_Avg_t* mov_avg_filter, float input)
{
    mov_avg_filter->sum -= mov_avg_filter->out_buf[mov_avg_filter->buf_index];

    mov_avg_filter->out_buf[mov_avg_filter->buf_index] = input;

    mov_avg_filter->sum += input;

    mov_avg_filter->buf_index++;
    if (mov_avg_filter->buf_index >= WINDOW_LENGTH)
        mov_avg_filter->buf_index = 0;

    mov_avg_filter->out = mov_avg_filter->sum / WINDOW_LENGTH;

    return mov_avg_filter->out;
}

