################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Filters/Src/FIRFilter.c \
../Filters/Src/IIRFilter_Moving_Avg.c \
../Filters/Src/IIRFilter_Order1.c \
../Filters/Src/KalmanRollPitch.c 

OBJS += \
./Filters/Src/FIRFilter.o \
./Filters/Src/IIRFilter_Moving_Avg.o \
./Filters/Src/IIRFilter_Order1.o \
./Filters/Src/KalmanRollPitch.o 

C_DEPS += \
./Filters/Src/FIRFilter.d \
./Filters/Src/IIRFilter_Moving_Avg.d \
./Filters/Src/IIRFilter_Order1.d \
./Filters/Src/KalmanRollPitch.d 


# Each subdirectory must supply rules for building sources it contributes
Filters/Src/%.o Filters/Src/%.su Filters/Src/%.cyclo: ../Filters/Src/%.c Filters/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F401xE -c -I"C:/Users/dalya/STM32CubeIDE/workspace_1.18.1/DSP_Test1_old/DSP_Test1_old/Filters/Inc" -I"C:/Users/dalya/STM32CubeIDE/workspace_1.18.1/DSP_Test1_old/DSP_Test1_old/MPU6050/Inc" -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Filters-2f-Src

clean-Filters-2f-Src:
	-$(RM) ./Filters/Src/FIRFilter.cyclo ./Filters/Src/FIRFilter.d ./Filters/Src/FIRFilter.o ./Filters/Src/FIRFilter.su ./Filters/Src/IIRFilter_Moving_Avg.cyclo ./Filters/Src/IIRFilter_Moving_Avg.d ./Filters/Src/IIRFilter_Moving_Avg.o ./Filters/Src/IIRFilter_Moving_Avg.su ./Filters/Src/IIRFilter_Order1.cyclo ./Filters/Src/IIRFilter_Order1.d ./Filters/Src/IIRFilter_Order1.o ./Filters/Src/IIRFilter_Order1.su ./Filters/Src/KalmanRollPitch.cyclo ./Filters/Src/KalmanRollPitch.d ./Filters/Src/KalmanRollPitch.o ./Filters/Src/KalmanRollPitch.su

.PHONY: clean-Filters-2f-Src

