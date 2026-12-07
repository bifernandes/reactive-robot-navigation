/*
 * File: microros_transport.h
 *
 * Declarações do transporte customizado do micro-ROS via USART2 + DMA
 * e seus alocadores compatíveis com FreeRTOS (implementação na lib
 * micro_ros_stm32cubemx_utils).
 */

#ifndef COMMUNICATION_MICROROS_TRANSPORT_H
#define COMMUNICATION_MICROROS_TRANSPORT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>
#include <uxr/client/transport.h>

/* micro_ros_stm32cubemx_utils/extra_sources/microros_transports/dma_transport.c */
bool cubemx_transport_open(struct uxrCustomTransport * transport);
bool cubemx_transport_close(struct uxrCustomTransport * transport);
size_t cubemx_transport_write(struct uxrCustomTransport * transport, const uint8_t * buf, size_t len, uint8_t * err);
size_t cubemx_transport_read(struct uxrCustomTransport * transport, uint8_t * buf, size_t len, int timeout, uint8_t * err);

/* micro_ros_stm32cubemx_utils/extra_sources/microros_allocators.c */
void * microros_allocate(size_t size, void * state);
void microros_deallocate(void * pointer, void * state);
void * microros_reallocate(void * pointer, size_t size, void * state);
void * microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void * state);

#ifdef __cplusplus
}
#endif

#endif /* COMMUNICATION_MICROROS_TRANSPORT_H */
