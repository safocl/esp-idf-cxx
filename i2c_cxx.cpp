/*
 * SPDX-FileCopyrightText: 2020-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "driver/i2c_master.h"
#include "esp_exception.hpp"
#ifdef __cpp_exceptions

#include "i2c_cxx.hpp"

using namespace std;

namespace idf {

#define I2C_CHECK_THROW(err) CHECK_THROW_SPECIFIC((err), I2CException)

/**
 * I2C bus are defined in the header files, let's check that the values are correct
 */
#if SOC_I2C_NUM >= 2
static_assert(I2C_NUM_1 == 1, "I2C_NUM_1 must be equal to 1");
#endif // SOC_I2C_NUM >= 2

esp_err_t check_i2c_num(uint32_t i2c_num) noexcept
{
    if (i2c_num >= I2C_NUM_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    return ESP_OK;
}

esp_err_t check_i2c_addr(uint32_t addr) noexcept
{
    // maximum I2C address currently supported in the C++ classes is 127
    if (addr > 0x7f) {
        return ESP_ERR_INVALID_ARG;
    }

    return ESP_OK;
}

I2CException::I2CException(esp_err_t error) : ESPException(error) { }

I2CTransferException::I2CTransferException(esp_err_t error) : I2CException(error) { }

I2CAddress::I2CAddress(uint8_t addr) : StrongValueComparable<uint8_t> (addr)
{
    esp_err_t error = check_i2c_addr(addr);
    if (error != ESP_OK) {
        throw I2CException(error);
    }
}

void I2CMasterDevice:: transmit(const std::span<const std::byte> writeBuffer, std::chrono::milliseconds xFerTimeout){
    CHECK_THROW(i2c_master_transmit(deviceHandle.get(), reinterpret_cast<const std::uint8_t*>(writeBuffer.data()), writeBuffer.size(), xFerTimeout.count()));
}

void I2CMasterDevice:: multiBufferTransmit(const std::span<i2c_master_transmit_multi_buffer_info_t> writeBuffers, std::chrono::milliseconds xFerTimeout){
    CHECK_THROW(i2c_master_multi_buffer_transmit(deviceHandle.get(), writeBuffers.data(), writeBuffers.size(), xFerTimeout.count()));
}

void I2CMasterDevice:: transmitReceive(const std::span<const std::byte> writeBuffer, std::span<std::byte> readBuffer, std::chrono::milliseconds xFerTimeout){
    CHECK_THROW(i2c_master_transmit_receive(deviceHandle.get(), reinterpret_cast<const std::uint8_t*>(writeBuffer.data()), writeBuffer.size(), reinterpret_cast<std::uint8_t*>(readBuffer.data()), readBuffer.size(), xFerTimeout.count()));
}

void I2CMasterDevice:: receive(std::span<std::byte> readBuffer, std::chrono::milliseconds xFerTimeout){
    CHECK_THROW(i2c_master_receive(deviceHandle.get(), reinterpret_cast<std::uint8_t*>(readBuffer.data()), readBuffer.size(), xFerTimeout.count()));
}

void I2CMasterDevice::changeAddress(I2CAddress address, std::chrono::milliseconds xFerTimeout){
    CHECK_THROW(i2c_master_device_change_address(deviceHandle.get(), address.get_value(), xFerTimeout.count()));
}

void I2CMasterDevice::executeDefinedOperations(std::span<i2c_operation_job_t> operations, std::chrono::milliseconds xFerTimeout){
    CHECK_THROW(i2c_master_execute_defined_operations(deviceHandle.get(), operations.data(), operations.size(), xFerTimeout.count()));
}
} // idf

#endif // __cpp_exceptions
