################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Application/telemetry/resource_telemetry.c \
../Application/telemetry/timing_telemetry.c 

OBJS += \
./Application/telemetry/resource_telemetry.o \
./Application/telemetry/timing_telemetry.o 

C_DEPS += \
./Application/telemetry/resource_telemetry.d \
./Application/telemetry/timing_telemetry.d 


# Each subdirectory must supply rules for building sources it contributes
Application/telemetry/%.o Application/telemetry/%.su Application/telemetry/%.cyclo: ../Application/telemetry/%.c Application/telemetry/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Middlewares/Third_Party/FreeRTOS/Source/include -I../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -I../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../micro_ros_stm32cubemx_utils/microros_static_library_ide/libmicroros/include -I../Application -I../Application/apf -I../Application/communication -I../Application/telemetry -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Application-2f-telemetry

clean-Application-2f-telemetry:
	-$(RM) ./Application/telemetry/resource_telemetry.cyclo ./Application/telemetry/resource_telemetry.d ./Application/telemetry/resource_telemetry.o ./Application/telemetry/resource_telemetry.su ./Application/telemetry/timing_telemetry.cyclo ./Application/telemetry/timing_telemetry.d ./Application/telemetry/timing_telemetry.o ./Application/telemetry/timing_telemetry.su

.PHONY: clean-Application-2f-telemetry

