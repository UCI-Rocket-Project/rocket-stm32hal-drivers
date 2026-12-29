#include "tc_max31855_spi.h"
#include <optional>

TcMax31855Spi::TcMax31855Spi(SPI_HandleTypeDef *hspi, GPIO_TypeDef *csPort, uint16_t csPin) : _hspi(hspi), _csPort(csPort), _csPin(csPin) {}

bool TcMax31855Spi::StartReadAsync() {
    if (_state != DriverState::IDLE && _state != DriverState::ERROR) return false;
    // check the shared bus before asserting CS so we don't mess up another sensor' read
    if (HAL_SPI_GetState(_hspi) != HAL_SPI_STATE_READY) return false;

    for (auto &byte : _rxBuffer) byte = 0;
    _state = DriverState::RECEIVING;
    HAL_GPIO_WritePin(_csPort, _csPin, GPIO_PIN_RESET);            // start SPI transaction
    HAL_StatusTypeDef response = HAL_SPI_Receive_IT(_hspi, _rxBuffer, 4);  // read 8-bits four times from MISO line
    if (response == HAL_OK) return true;

    HAL_GPIO_WritePin(_csPort, _csPin, GPIO_PIN_SET);
    _state = DriverState::ERROR;
    return false;
}

void TcMax31855Spi::HandleRxComplete() {
    if (_state != DriverState::RECEIVING) return;
    HAL_GPIO_WritePin(_csPort, _csPin, GPIO_PIN_SET);
    // Publish only complete frames so the receive buffer can be reused immediately.
    _completedFrame = ((uint32_t)_rxBuffer[0] << 24) | ((uint32_t)_rxBuffer[1] << 16) | ((uint32_t)_rxBuffer[2] << 8) | ((uint32_t)_rxBuffer[3]);
    _dataReady = true;
    _state = DriverState::IDLE;
}

void TcMax31855Spi::HandleError() {
    if (_state != DriverState::RECEIVING) return;
    HAL_GPIO_WritePin(_csPort, _csPin, GPIO_PIN_SET);
    _state = DriverState::ERROR;
}

bool TcMax31855Spi::IsDataReady() const {
    return _dataReady;
}

std::optional<TcMax31855Spi::Data> TcMax31855Spi::FetchData() {
    if (!IsDataReady()) return std::nullopt;

    // Consume the latest data with interrupts disabled so it can't be written to while
    // we snapshot it
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t d = _completedFrame;
    _dataReady = false;
    __set_PRIMASK(primask);

    TcMax31855Spi::Data data;

    // detect no data
    if (d == 0) {
        return std::nullopt;
    }
    // detect fault
    if (d & 0x10000) {
        return std::nullopt;
    }

    // TC temperature is bit 31 to bit 18
    int32_t tcTempBits = ((d >> 18) & 0x3FFF);
    if (tcTempBits & (1 << 13)) tcTempBits |= 0xFFFFC000;  // sign extend
    data.tcTemperature = tcTempBits / 4.0f;                // 0.25 degrees per LSB

    // internal temperature is bit 15 to bit 4
    int32_t inTempBits = ((d >> 4) & 0xFFF);
    if (inTempBits & (1 << 11)) inTempBits |= 0xFFFFF000;  // sign extend
    data.internalTemperature = inTempBits / 16.0f;         // 0.0625 degrees per LSB

    data.valid = true;
    return data;
}
