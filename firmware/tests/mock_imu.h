#ifndef MOCK_IMU_H
#define MOCK_IMU_H
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#define GPIO_IMU_PORT 1U
#define GPIO_IMU_CS_PIN (1U << 6)
#define IMU_SPI_INST 1U
void DL_GPIO_setPins(unsigned int port, uint32_t pins);
void DL_GPIO_clearPins(unsigned int port, uint32_t pins);
bool DL_SPI_isTXFIFOFull(unsigned int spi);
bool DL_SPI_isRXFIFOEmpty(unsigned int spi);
void DL_SPI_transmitData8(unsigned int spi, uint8_t tx);
uint8_t DL_SPI_receiveData8(unsigned int spi);
bool DL_SPI_isBusy(unsigned int spi);
#endif
