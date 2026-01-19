/*
 * SPDX-FileCopyrightText: 2020-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#ifndef __cpp_exceptions
#error I2C class can only be used when __cpp_exceptions is enabled. Enable CONFIG_COMPILER_CXX_EXCEPTIONS in Kconfig
#endif

#include <exception>
#include <memory>
#include <chrono>
#include <vector>
#include <future>
#include <utility>
#include <span>

#include "sdkconfig.h"
#include "esp_exception.hpp"
#include "system_cxx.hpp"
#include "gpio_cxx.hpp"

#include <driver/i2c_master.h>
#include <driver/i2c_slave.h>

namespace idf {

/**
 * @brief Check if the provided numerical value is a valid I2C address.
 *
 * @param addr raw number to be checked.
 * @return ESP_OK if \c addr is a valid I2C address, otherwise ESP_ERR_INVALID_ARG.
 */
esp_err_t check_i2c_addr(uint32_t addr) noexcept;

struct I2CException : public ESPException {
    I2CException(esp_err_t error);
};

struct I2CTransferException : public I2CException {
    I2CTransferException(esp_err_t error);
};

/**
 * @brief Represents a valid SDA signal pin number.
 */
class SDA_type;
using SDA_GPIO = GPIONumBase<class SDA_type>;

/**
 * @brief Represents a valid SCL signal pin number.
 */
class SCL_type;
using SCL_GPIO = GPIONumBase<class SCL_type>;

/**
 * @brief Valid representation of I2C address.
 *
 * Instances of this class are guaranteed to always contain a valid I2C address.
 */
class I2CAddress : public StrongValueComparable<uint8_t> {
public:
    /**
     *
     */
    explicit I2CAddress(uint8_t addr);
};

// typedef enum {
//     I2C_NUM_0 = 0,              /*!< I2C port 0 */
// #if SOC_HP_I2C_NUM >= 2
//     I2C_NUM_1,                  /*!< I2C port 1 */
// #endif /* SOC_HP_I2C_NUM >= 2 */
// #if SOC_LP_I2C_NUM >= 1
//     LP_I2C_NUM_0,               /*< LP_I2C port 0 */
// #endif /* SOC_LP_I2C_NUM >= 1 */
//     I2C_NUM_MAX,                /*!< I2C port max */
// }

enum class I2CPort : i2c_port_num_t{
    I2C0 = I2C_NUM_0,
#if SOC_HP_I2C_NUM == 2
    I2C1 = I2C_NUM_1,
#endif
};

class I2CMasterDevice final {
    using MasterDeviceType = std::remove_pointer_t<i2c_master_dev_handle_t>;

    I2CMasterDevice(i2c_master_dev_handle_t h) : deviceHandle(h, [](i2c_master_dev_handle_t h){CHECK_THROW(i2c_master_bus_rm_device(h));}){}
public:

    template<I2CPort PORT>
    friend class I2CMasterBus;

// i2c_master_execute_defined_operations(i2c_master_dev_handle_t i2c_dev, i2c_operation_job_t *i2c_operation, size_t operation_list_num, int xfer_timeout_ms)

    void transmit(const std::span<std::byte> writeBuffer, std::chrono::milliseconds xFerTimeout);
    void multiBufferTransmit(const std::vector<std::span<std::byte>>& writeBuffers, std::chrono::milliseconds xFerTimeout);
    void transmitReceive(std::span<std::byte> writeBuffer, std::span<std::byte> readBuffer, std::chrono::milliseconds xFerTimeout);
    void receive(std::span<std::byte> readBuffer, std::chrono::milliseconds xFerTimeout);

    template < class OnTransDone >
        requires std::convertible_to< OnTransDone, decltype(i2c_master_event_callbacks_t::on_trans_done) >
    void registerEventCallbacks(OnTransDone&& onTransDone);

    void changeAddress(I2CAddress address, std::chrono::milliseconds xFerTimeout);

    /// NOTE: Should this be avaible?
    void executeDefinedOperations(std::span<i2c_operation_job_t> operations, std::chrono::milliseconds xFerTimeout);

    struct WriteOperation final {
        bool ackCheck;
        std::span<std::byte> data;
    };
    void executeDefinedWriteOperations(std::span<WriteOperation> operations, std::chrono::milliseconds xFerTimeout);

    enum class AckValue : std::underlying_type_t<i2c_ack_value_t> {
        Ack = I2C_ACK_VAL,  /**< Acknowledge (ACK) signal */
        Nack = I2C_NACK_VAL, /**< Not Acknowledge (NACK) signal */
    };
    struct ReadOperation final {
        AckValue ackValue;
        std::span<std::byte> data;
    };
    void executeDefinedReadOperations(std::span<ReadOperation> operations, std::chrono::milliseconds xFerTimeout);

private:
    std::shared_ptr<MasterDeviceType> deviceHandle;
};

template<I2CPort PORT>
class I2CMasterBus final  {

    static_assert(PORT == I2CPort::I2C0
#if SOC_HP_I2C_NUM == 2
            || PORT == I2CPort::I2C1
#endif
    );

    explicit I2CMasterBus(i2c_master_bus_handle_t handle) noexcept : busHandle(handle) {counter++;}
public:
    I2CMasterBus(SDA_GPIO sdaIoNum,
            SCL_GPIO sclIoNum,
            i2c_clock_source_t clkSource,
            uint8_t glitchIgnoreCnt,
            int intrPriority,
            size_t transQueueDepth,
            bool enableInternalPullup,
            bool allowPd){
        i2c_master_bus_config_t c{
                        std::to_underlying(PORT),
                        sdaIoNum,
                        sclIoNum,
                        {clkSource},
                        glitchIgnoreCnt,
                        intrPriority,
                        transQueueDepth,
                        {enableInternalPullup, allowPd}
                    };

        CHECK_THROW(i2c_new_master_bus(&c, &busHandle));
        counter++;
    }


    ~I2CMasterBus(){
            if (counter > 0)
                counter--;
            else
                i2c_del_master_bus(busHandle);
    }

    /// TODO: Should this be avaible?
    static I2CMasterBus getMasterBus(){
        i2c_master_bus_handle_t h;
        CHECK_THROW(i2c_master_get_bus_handle(std::to_underlying(PORT), &h));

        return I2CMasterBus(h);
    }

    I2CMasterDevice addDevice(const i2c_device_config_t& devConfig);

    enum class ProbeResult {
        Ok = ESP_OK,
        NotFound = ESP_ERR_NOT_FOUND,
        TimeOut = ESP_ERR_TIMEOUT,
    };
    ProbeResult probe(I2CAddress address, std::chrono::milliseconds timeout) noexcept;
    void reset();
    void waitAllDone(std::chrono::milliseconds timeout);

private:
    // std::shared_ptr<HandleOwnedType> busPtr;

    i2c_master_bus_handle_t busHandle;

    inline static std::size_t counter{};
};

extern template
class I2CMasterBus<I2CPort::I2C0>;

extern template
class I2CMasterBus<I2CPort::I2C1>;

template<I2CPort PORT>
    I2CMasterDevice I2CMasterBus<PORT>::addDevice(const i2c_device_config_t& devConfig){
        i2c_master_dev_handle_t h;
        CHECK_THROW(i2c_master_bus_add_device(busHandle, &devConfig, &h));
        return {h};
    }

template<I2CPort PORT>
    I2CMasterBus<PORT>::ProbeResult I2CMasterBus<PORT>::probe(I2CAddress address, std::chrono::milliseconds timeout) noexcept {
        return i2c_master_probe(busHandle, address.get_value(), timeout.count());
    }

template<I2CPort PORT>
    void I2CMasterBus<PORT>::reset(){CHECK_THROW(i2c_master_bus_reset(busHandle));}

template<I2CPort PORT>
    void I2CMasterBus<PORT>::waitAllDone(std::chrono::milliseconds timeout){CHECK_THROW(i2c_master_bus_wait_all_done(busHandle, timeout.count()));}

#if CONFIG_SOC_I2C_SUPPORT_SLAVE

#endif // CONFIG_SOC_I2C_SUPPORT_SLAVE

// template<typename TransferT>
// std::future<typename TransferT::TransferReturnT> I2CMaster::transfer(I2CAddress i2c_addr, std::shared_ptr<TransferT> xfer)
// {
//     if (!xfer) throw I2CException(ESP_ERR_INVALID_ARG);
//
//     return std::async(std::launch::async, [this](std::shared_ptr<TransferT> xfer, I2CAddress i2c_addr) {
//         return xfer->do_transfer(i2c_num, i2c_addr);
//     }, xfer, i2c_addr);
// }

} // idf
