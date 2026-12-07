################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Application/communication/communication_task.c 

OBJS += \
./Application/communication/communication_task.o 

C_DEPS += \
./Application/communication/communication_task.d 


# Each subdirectory must supply rules for building sources it contributes
Application/communication/%.o Application/communication/%.su Application/communication/%.cyclo: ../Application/communication/%.c Application/communication/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Middlewares/Third_Party/FreeRTOS/Source/include -I../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -I../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../micro_ros_stm32cubemx_utils/microros_static_library_ide/libmicroros/include -I../Application -I../Application/apf -I../Application/communication -I../Application/telemetry -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Application-2f-communication

clean-Application-2f-communication:
	-$(RM) ./Application/communication/communication_task.cyclo ./Application/communication/communication_task.d ./Application/communication/communication_task.o ./Application/communication/communication_task.su

.PHONY: clean-Application-2f-communication

