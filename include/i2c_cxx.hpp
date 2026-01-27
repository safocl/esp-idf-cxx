/*
 * SPDX-FileCopyrightText: 2020-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <cstdint>
#include <type_traits>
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

enum class I2CPort : i2c_port_num_t{
    I2C0 = I2C_NUM_0,
#if SOC_HP_I2C_NUM == 2
    I2C1 = I2C_NUM_1,
#endif
};

struct WriteOperation final : i2c_operation_job_t {
public:
    WriteOperation(bool ackCheck, std::span<const std::byte> data) :
        i2c_operation_job_t(i2c_operation_job_t{.command = i2c_master_command_t::I2C_MASTER_CMD_WRITE,
                                                .write = {.ack_check = ackCheck,
                                                          .data = reinterpret_cast<const uint8_t *>(data.data()),
                                                          .total_bytes = data.size_bytes()}
                                                }){}
};
static_assert(std::is_pointer_interconvertible_base_of_v<i2c_operation_job_t, WriteOperation>);
static_assert(sizeof(i2c_operation_job_t) == sizeof(WriteOperation));

struct ReadOperation final : i2c_operation_job_t {
public:
    enum struct AckValue : std::underlying_type_t<i2c_ack_value_t> {
        Ack = I2C_ACK_VAL,  /**< Acknowledge (ACK) signal */
        Nack = I2C_NACK_VAL, /**< Not Acknowledge (NACK) signal */
    };

    ReadOperation(AckValue ackValue, std::span<std::byte> data) :
        i2c_operation_job_t(i2c_operation_job_t{.command = i2c_master_command_t::I2C_MASTER_CMD_READ,
                                                .read = {. ack_value = static_cast<i2c_ack_value_t>(ackValue),
                                                         .data = reinterpret_cast<uint8_t *>(data.data()),
                                                         .total_bytes = data.size_bytes()}
                                                }){}
};
static_assert(std::is_pointer_interconvertible_base_of_v<i2c_operation_job_t, ReadOperation>);
static_assert(sizeof(i2c_operation_job_t) == sizeof(ReadOperation));

struct StartOperation final : i2c_operation_job_t {
public:
    StartOperation() : i2c_operation_job_t(i2c_operation_job_t{.command = i2c_master_command_t::I2C_MASTER_CMD_START, .read = {}}){}
};
static_assert(std::is_pointer_interconvertible_base_of_v<i2c_operation_job_t, StartOperation>);
static_assert(sizeof(i2c_operation_job_t) == sizeof(StartOperation));

struct StopOperation final : i2c_operation_job_t {
public:
    StopOperation() : i2c_operation_job_t(i2c_operation_job_t{.command = i2c_master_command_t::I2C_MASTER_CMD_STOP, .read = {}}){}
};
static_assert(std::is_pointer_interconvertible_base_of_v<i2c_operation_job_t, StopOperation>);
static_assert(sizeof(i2c_operation_job_t) == sizeof(StopOperation));

class I2CMasterDevice final {
    using MasterDeviceType = std::remove_pointer_t<i2c_master_dev_handle_t>;

    I2CMasterDevice(i2c_master_dev_handle_t h) : handle(h, [](i2c_master_dev_handle_t h){CHECK_THROW(i2c_master_bus_rm_device(h));}){}
public:

    template<I2CPort PORT>
    friend class I2CMasterBus;

    void transmit(std::span<const std::byte> writeBuffer, std::chrono::milliseconds xFerTimeout);
    void multiBufferTransmit(std::span<i2c_master_transmit_multi_buffer_info_t> writeBuffers, std::chrono::milliseconds xFerTimeout);
    void transmitReceive(std::span<const std::byte> writeBuffer, std::span<std::byte> readBuffer, std::chrono::milliseconds xFerTimeout);
    void receive(std::span<std::byte> readBuffer, std::chrono::milliseconds xFerTimeout);

    template < class OnTransDone >
        requires std::convertible_to< OnTransDone, decltype(i2c_master_event_callbacks_t::on_trans_done) >
    void registerEventCallbacks(OnTransDone&& onTransDone, void* userData);

    void changeAddress(I2CAddress address, std::chrono::milliseconds xFerTimeout);

    void executeDefinedOperations(std::span<i2c_operation_job_t> operations, std::chrono::milliseconds xFerTimeout);

private:
    std::shared_ptr<MasterDeviceType> handle;
};

template < class OnTransDone >
    requires std::convertible_to< OnTransDone, decltype(i2c_master_event_callbacks_t::on_trans_done) >
void I2CMasterDevice::registerEventCallbacks(OnTransDone&& onTransDone, void* userData){
    CHECK_THROW(i2c_master_register_event_callbacks(handle.get(), {.on_trans_done = onTransDone}, userData));
}

template<I2CPort PORT>
class I2CMasterBus final  {

    static_assert(PORT == I2CPort::I2C0
#if SOC_HP_I2C_NUM == 2
            || PORT == I2CPort::I2C1
#endif
    );

    I2CMasterBus(i2c_master_bus_handle_t handle) noexcept : busHandle(handle) {counter++;}
public:
    I2CMasterBus(SDA_GPIO sdaIoNum,
                 SCL_GPIO sclIoNum,
                 i2c_clock_source_t clkSource,
                 uint8_t glitchIgnoreCnt,
                 int intrPriority,
                 size_t transQueueDepth,
                 bool enableInternalPullup,
                 bool allowPd) {
        const i2c_master_bus_config_t c{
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


    ~I2CMasterBus();

    I2CMasterBus(const I2CMasterBus&) noexcept;
    constexpr I2CMasterBus(I2CMasterBus&&) noexcept;

    I2CMasterBus& operator=(const I2CMasterBus&) noexcept;
    constexpr I2CMasterBus& operator=(I2CMasterBus&&) noexcept;

    /// TODO: Should this be avaible?
    static I2CMasterBus getMasterBus();

    I2CMasterDevice addDevice(const i2c_device_config_t& devConfig);

    enum class ProbeResult : esp_err_t {
        Ok = ESP_OK,
        NotFound = ESP_ERR_NOT_FOUND,
        TimeOut = ESP_ERR_TIMEOUT,
    };
    ProbeResult probe(I2CAddress address, std::chrono::milliseconds timeout) noexcept;
    void reset();
    void waitAllDone(std::chrono::milliseconds timeout);

private:
    i2c_master_bus_handle_t busHandle;

    inline static std::size_t counter{};
};

extern template
class I2CMasterBus<I2CPort::I2C0>;

extern template
class I2CMasterBus<I2CPort::I2C1>;


template<I2CPort PORT>
I2CMasterBus<PORT>::~I2CMasterBus(){
    if(busHandle) {
        if (counter > 0)
            counter--;
        else
            i2c_del_master_bus(busHandle);
    }
}

template<I2CPort PORT>
I2CMasterBus<PORT>::I2CMasterBus(const I2CMasterBus& other) noexcept : busHandle(other.busHandle){counter++;}
template<I2CPort PORT>
constexpr I2CMasterBus<PORT>::I2CMasterBus(I2CMasterBus&& other) noexcept : busHandle(std::exchange(other.busHandle, nullptr)){}

template<I2CPort PORT>
I2CMasterBus<PORT>& I2CMasterBus<PORT>::operator=(const I2CMasterBus& other) noexcept{
    busHandle = other.busHandle;
    counter++;
}

template<I2CPort PORT>
constexpr I2CMasterBus<PORT>& I2CMasterBus<PORT>::operator=(I2CMasterBus&& other) noexcept{
    busHandle = std::exchange(other.busHandle, nullptr);
}

template<I2CPort PORT>
I2CMasterDevice I2CMasterBus<PORT>::addDevice(const i2c_device_config_t& devConfig){
    i2c_master_dev_handle_t h;
    CHECK_THROW(i2c_master_bus_add_device(busHandle, &devConfig, &h));
    return {h};
}

template<I2CPort PORT>
I2CMasterBus<PORT> I2CMasterBus<PORT>::getMasterBus(){
    i2c_master_bus_handle_t h;
    CHECK_THROW(i2c_master_get_bus_handle(std::to_underlying(PORT), &h));

    return h;
}

template<I2CPort PORT>
I2CMasterBus<PORT>::ProbeResult I2CMasterBus<PORT>::probe(I2CAddress address, std::chrono::milliseconds timeout) noexcept {
    return static_cast<ProbeResult>(i2c_master_probe(busHandle, address.get_value(), timeout.count()));
}

template<I2CPort PORT>
void I2CMasterBus<PORT>::reset(){CHECK_THROW(i2c_master_bus_reset(busHandle));}

template<I2CPort PORT>
void I2CMasterBus<PORT>::waitAllDone(std::chrono::milliseconds timeout){
    CHECK_THROW(i2c_master_bus_wait_all_done(busHandle, timeout.count()));
}

#if CONFIG_SOC_I2C_SUPPORT_SLAVE

class I2CSlaveDevice{
    using SlaveDeviceType = std::remove_pointer_t<i2c_slave_dev_handle_t>;
public:
    I2CSlaveDevice(I2CPort port,
                   SDA_GPIO sdaIoNum,
                   SCL_GPIO sclIoNum,
                   i2c_clock_source_t clkSource,
                   uint32_t sendBufDepth,
                   uint32_t receiveBufDepth,
                   I2CAddress addr,
                   i2c_addr_bit_len_t addrBitLen,
                   int intrPriority,
                   bool enableInternalPullup,
                   bool allowPd
#if SOC_I2C_SLAVE_SUPPORT_BROADCAST
                   ,uint32_t broadcast_en
#endif
                   );


    std::uint32_t write(std::span<const std::byte> buffer, std::chrono::milliseconds xFerTimeout);

    template < class OnRequest, class OnReceive>
        requires std::convertible_to<OnRequest, decltype(i2c_slave_event_callbacks_t::on_request)>
              && std::convertible_to<OnReceive, decltype(i2c_slave_event_callbacks_t::on_receive)>
    void registerEventCallbacks(OnRequest&& onRequestCb, OnReceive&& onReceiveCb, void* userData);

private:
    std::shared_ptr<SlaveDeviceType> handle;
};

template < class OnRequest, class OnReceive>
    requires std::convertible_to<OnRequest, decltype(i2c_slave_event_callbacks_t::on_request)>
          && std::convertible_to<OnReceive, decltype(i2c_slave_event_callbacks_t::on_receive)>
void I2CSlaveDevice::registerEventCallbacks(OnRequest&& onRequestCb, OnReceive&& onReceiveCb, void* userData){
    const i2c_slave_event_callbacks_t cbs = {.on_request = onRequestCb, .on_receive = onReceiveCb};
    CHECK_THROW(i2c_slave_register_event_callbacks(handle.get(), &cbs, userData));
}
#endif // CONFIG_SOC_I2C_SUPPORT_SLAVE
} // idf
