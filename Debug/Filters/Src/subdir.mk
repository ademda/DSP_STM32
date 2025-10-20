################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Filters/Src/FIRFilter.c 

OBJS += \
./Filters/Src/FIRFilter.o 

C_DEPS += \
./Filters/Src/FIRFilter.d 


# Each subdirectory must supply rules for building sources it contributes
Filters/Src/%.o Filters/Src/%.su Filters/Src/%.cyclo: ../Filters/Src/%.c Filters/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F401xE -c -I"C:/Users/dalya/STM32CubeIDE/workspace_1.18.1/DSP_Test1/Filters/Inc" -I"C:/Users/dalya/STM32CubeIDE/workspace_1.18.1/DSP_Test1/MPU6050/Inc" -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Filters-2f-Src

clean-Filters-2f-Src:
	-$(RM) ./Filters/Src/FIRFilter.cyclo ./Filters/Src/FIRFilter.d ./Filters/Src/FIRFilter.o ./Filters/Src/FIRFilter.su

.PHONY: clean-Filters-2f-Src

