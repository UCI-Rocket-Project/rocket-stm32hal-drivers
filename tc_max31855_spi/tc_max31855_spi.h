#pragma once

#include <cstdint>
#include <optional>

#include "main.h" // # includes "stm32xxxx_hal.h"


class TcMax31855Spi {
  public:
    typedef struct Data {
        bool valid = false;
        // tc temperature data in degrees celsius
        float tcTemperature = 0.0f;
        // reference internal temperature in degrees celsius
        float internalTemperature = 0.0f;
    } Data;

    /**
     * @param hspi SPI bus handler
     * @param csPort chip select GPIO port
     * @param csPin chip select GPIO pin
     * @param timeout serial bus timeout in milliseconds
     * @note The timeout comment describes the former blocking API; asynchronous reads have no timeout parameter.
     */
    TcMax31855Spi(SPI_HandleTypeDef *hspi, GPIO_TypeDef *csPort, uint16_t csPin);

    // Returns false if this instance has unread data, the bus is busy, or starting the transfer fails.
    // Start reads from foreground code; one SPI transaction may be active on a shared bus.
    bool StartReadAsync();
    bool IsDataReady() const;
    // Returns nullopt until reception completes; invalid sensor frames return Data with valid == false.
    // Fetching consumes the frame and permits the next read.
    std::optional<Data> FetchData();

    // Called by the SPI callback router for this instance's bus.
    void HandleRxComplete();
    void HandleError();

  private:
    enum class DriverState { IDLE, RECEIVING, DATA_READY, ERROR };

    SPI_HandleTypeDef *_hspi;
    GPIO_TypeDef *_csPort;
    uint16_t _csPin;
    volatile DriverState _state = DriverState::IDLE;
    uint8_t _rxBuffer[4] = {};
};
