################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Application/apf/apf_controller.c \
../Application/apf/apf_core.c \
../Application/apf/controller_task.c 

OBJS += \
./Application/apf/apf_controller.o \
./Application/apf/apf_core.o \
./Application/apf/controller_task.o 

C_DEPS += \
./Application/apf/apf_controller.d \
./Application/apf/apf_core.d \
./Application/apf/controller_task.d 


# Each subdirectory must supply rules for building sources it contributes
Application/apf/%.o Application/apf/%.su Application/apf/%.cyclo: ../Application/apf/%.c Application/apf/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Middlewares/Third_Party/FreeRTOS/Source/include -I../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 -I../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../micro_ros_stm32cubemx_utils/microros_static_library_ide/libmicroros/include -I../Application -I../Application/apf -I../Application/communication -I../Application/telemetry -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Application-2f-apf

clean-Application-2f-apf:
	-$(RM) ./Application/apf/apf_controller.cyclo ./Application/apf/apf_controller.d ./Application/apf/apf_controller.o ./Application/apf/apf_controller.su ./Application/apf/apf_core.cyclo ./Application/apf/apf_core.d ./Application/apf/apf_core.o ./Application/apf/apf_core.su ./Application/apf/controller_task.cyclo ./Application/apf/controller_task.d ./Application/apf/controller_task.o ./Application/apf/controller_task.su

.PHONY: clean-Application-2f-apf

