#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 德州仪器 INA228 数字功率监测芯片（I2C）驱动模块 / Driver Module for the Texas Instruments INA228 digital power monitor over I2C
depends: []
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>

#include "i2c.hpp"
#include "logger.hpp"
#include "message.hpp"
#include "mutex.hpp"
#include "thread.hpp"
#include "timebase.hpp"

namespace INA228Detail
{
struct DeviceAccess
{
  DeviceAccess(LibXR::I2C& bus, uint16_t address, std::chrono::milliseconds timeout)
      : device_(bus.RegisterDevice(address)),
        read_(LibXR::MakeSync(device_.MemRead, timeout)),
        write_(LibXR::MakeSync(device_.MemWrite, timeout))
  {
  }

  LibXR::I2CDevice device_;
  LibXR::SyncTimed<&LibXR::I2CDevice::MemRead> read_;
  LibXR::SyncTimed<&LibXR::I2CDevice::MemWrite> write_;
};
}  // namespace INA228Detail

/**
 * @brief INA228 数字功率监测模块，由独立采样线程负责配置重试与周期读取，支持连续转换和单次触发。
 *        INA228 digital power monitor with a dedicated sampling thread for setup retry
 *        and periodic readout, supporting continuous and single-shot conversion.
 */
class INA228
{
 public:
  /**
   * @brief 所有启用通道的硬件平均次数（ADC_CONFIG[2:0]）。
   *        Hardware averaging count for all enabled channels (ADC_CONFIG[2:0]).
   */
  enum class Averaging : uint8_t
  {
    AVG_1 = 0,
    AVG_4 = 1,
    AVG_16 = 2,
    AVG_64 = 3,
    AVG_128 = 4,
    AVG_256 = 5,
    AVG_512 = 6,
    AVG_1024 = 7,
  };

  /**
   * @brief 单通道 ADC 转换时间，单位 µs。
   *        ADC conversion time per channel in µs.
   */
  enum class ConversionTime : uint8_t
  {
    US_50 = 0,
    US_84 = 1,
    US_150 = 2,
    US_280 = 3,
    US_540 = 4,
    US_1052 = 5,
    US_2074 = 6,
    US_4120 = 7,
  };

  /**
   * @brief 配置或采样结果。
   *        Configuration or sampling result.
   */
  enum class Status : uint8_t
  {
    NOT_READY,           ///< 尚无可用的转换结果
                         ///< No completed conversion available
    OK,                  ///< 本次采样有效
                         ///< Valid sample
    I2C_ERROR,           ///< 总线读写失败
                         ///< I2C transaction failed
    DEVICE_MISMATCH,     ///< 地址、厂商或器件标识不匹配
                         ///< Invalid address, manufacturer or device ID
    MEMORY_ERROR,        ///< 芯片校准存储器校验失败
                         ///< Trim memory checksum error
    MATH_OVERFLOW,       ///< 芯片内部运算溢出
                         ///< Arithmetic overflow
    ENERGY_OVERFLOW,     ///< 能量累加器溢出
                         ///< Energy accumulator overflow
    CHARGE_OVERFLOW,     ///< 电荷累加器溢出
                         ///< Charge accumulator overflow
    CONVERSION_TIMEOUT,  ///< 单次转换超时
                         ///< Single-shot deadline exceeded
  };

  /**
   * @brief 发布的测量结果。
   *        Published measurement.
   */
  struct Data
  {
    float shunt_voltage_v = 0.0f;       ///< 分流电压 (V)
                                        ///< Shunt voltage (V)
    float bus_voltage_v = 0.0f;         ///< 总线电压 (V)
                                        ///< Bus voltage (V)
    float current_a = 0.0f;             ///< 电流 (A)
                                        ///< Current (A)
    float power_w = 0.0f;               ///< 芯片计算的无符号功率 (W)
                                        ///< Unsigned device power (W)
    float energy_j = 0.0f;              ///< 连续模式下累计的能量 (J)
                                        ///< Accumulated energy in continuous mode (J)
    float charge_c = 0.0f;              ///< 连续模式下累计的带符号电荷 (C)
                                        ///< Signed charge in continuous mode (C)
    float die_temperature_c = 0.0f;     ///< 芯片温度 (°C)
                                        ///< Die temperature (°C)
    uint32_t timestamp_ms = 0;          ///< 读取结束或出错时刻 (LibXR::Timebase, ms)
                                        ///< Read completion or failure time (ms)
    bool valid = false;                 ///< 本次采样有效
                                        ///< The sample is valid
    bool has_die_temp = false;          ///< 已启用结温采样
                                        ///< Die temperature sampling enabled
    Status status = Status::NOT_READY;  ///< 配置或采样结果
                                        ///< Configuration or sampling result
    uint16_t diag_alert = 0;            ///< 原始 DIAG_ALRT，未读到时为 0
                                        ///< Raw DIAG_ALRT, zero if unavailable
    bool accumulators_valid = false;    ///< 能量与电荷字段可用
                                        ///< Energy and charge fields are valid
  };

  /**
   * @brief INA228 配置参数。
   *        INA228 configuration parameters.
   */
  struct Param
  {
    /// 7 位器件地址 0x40 至 0x4F，不含读写位。
    /// 7-bit address from 0x40 to 0x4F without the R/W bit.
    uint16_t i2c_addr;
    /// 分流电阻 (µΩ)，0 按 5000 处理。
    /// Shunt resistance in µΩ. Zero selects 5000 µΩ.
    uint32_t shunt_resistor_uohm;
    /// 为 true 时选择 ±40.96 mV 量程，否则为 ±163.84 mV。
    /// Select ±40.96 mV when true and ±163.84 mV otherwise.
    bool adcrange_div4;
    /// 读取或触发的最小间隔 (ms)，0 按 1 处理。
    /// Minimum interval between reads or triggers in ms. Zero selects 1 ms.
    uint32_t sample_interval_ms;
    /// 发布测量结果的 Topic 名称。
    /// Name of the Topic that publishes the measurement.
    const char* data_topic_name;
    /// 构造时尝试配置，失败后由采样线程重试。
    /// Attempt setup at construction and retry in the sampling thread on failure.
    bool auto_init;
    /// 所有启用通道的平均次数
    /// Averaging count for all enabled channels
    Averaging averaging = Averaging::AVG_1;
    /// 总线电压转换时间
    /// Bus voltage conversion time
    ConversionTime bus_conv_time = ConversionTime::US_1052;
    /// 分流电压转换时间
    /// Shunt voltage conversion time
    ConversionTime shunt_conv_time = ConversionTime::US_1052;
    /// 芯片温度转换时间
    /// Die temperature conversion time
    ConversionTime temp_conv_time = ConversionTime::US_1052;
    /// 启用芯片温度转换和读取
    /// Enable die temperature conversion and readout
    bool sample_die_temp = true;
    /// 传给 LibXR 的阻塞操作超时，设备句柄接口仅限制排队时间。
    /// LibXR blocking timeout in ms. Device handles apply it to queueing only.
    uint32_t i2c_timeout_ms = 50;
    /// 自动配置重试间隔，0 按 1 ms 处理。
    /// Automatic configuration retry interval, at least 1 ms.
    uint32_t retry_interval_ms = 1000;
    /// 单次触发模式读完本轮后再触发下一轮，硬件能量与电荷无效。
    /// In single-shot mode, read one round before starting the next.
    /// Hardware energy and charge are unavailable in this mode.
    bool triggered = false;
    /// 单次触发至读完的时限，包含平均、轮询与读取。0 按 15000 ms 处理。
    /// Single-shot deadline through readout, in ms. Zero selects 15000 ms.
    uint32_t conversion_timeout_ms = 15000;
    /// 采样线程栈深度，0 按 1024 处理。
    /// Sampling thread stack depth. Zero selects 1024.
    size_t task_stack_depth = 1024;
  };

  /**
   * @brief 自动初始化只尝试一次，后续配置重试与采样由独立线程执行。
   *        Attempt automatic setup once; a dedicated thread handles retries and sampling.
   *
   * @param i2c INA228 所在的 I2C 总线，生命周期须覆盖模块实例。
   *            I2C bus that outlives the module instance.
   * @param param 配置参数。
   *              Configuration parameters.
   */
  INA228(LibXR::I2C& i2c,
         const Param& param = {.i2c_addr = 64,
                               .shunt_resistor_uohm = 5000,
                               .adcrange_div4 = false,
                               .sample_interval_ms = 100,
                               .data_topic_name = "ina228_data",
                               .auto_init = true,
                               .averaging = INA228::Averaging::AVG_1,
                               .bus_conv_time = INA228::ConversionTime::US_1052,
                               .shunt_conv_time = INA228::ConversionTime::US_1052,
                               .temp_conv_time = INA228::ConversionTime::US_1052,
                               .sample_die_temp = true,
                               .i2c_timeout_ms = 50,
                               .retry_interval_ms = 1000,
                               .triggered = false,
                               .conversion_timeout_ms = 15000,
                               .task_stack_depth = 1024})
      : adcrange_div4_(param.adcrange_div4),
        adc_config_(BuildAdcConfig(param)),
        sample_interval_ms_(param.sample_interval_ms == 0 ? 1 : param.sample_interval_ms),
        auto_init_(param.auto_init),
        retry_interval_ms_(param.retry_interval_ms == 0 ? 1 : param.retry_interval_ms),
        triggered_(param.triggered),
        conversion_timeout_ms_(
            param.conversion_timeout_ms == 0 ? 15000 : param.conversion_timeout_ms),
        topic_data_(LibXR::Topic::CreateTopic<Data>(param.data_topic_name))
  {
    if (param.i2c_addr >= 0x40u && param.i2c_addr <= 0x4Fu)
    {
      device_.emplace(i2c, param.i2c_addr,
                      std::chrono::milliseconds{Timeout(param.i2c_timeout_ms)});
    }

    // SHUNT_CAL 固定为 0x1000，分流电阻和量程决定电流换算系数。
    // With SHUNT_CAL fixed at 0x1000, the shunt and range set the current scale.
    const uint32_t shunt_uohm =
        param.shunt_resistor_uohm == 0 ? 5000u : param.shunt_resistor_uohm;
    shunt_voltage_lsb_v_ = adcrange_div4_ ? 78.125e-9f : 312.5e-9f;
    current_lsb_a_ = shunt_voltage_lsb_v_ * 1.0e6f / static_cast<float>(shunt_uohm);
    power_lsb_w_ = 3.2f * current_lsb_a_;
    energy_lsb_j_ = 16.0f * power_lsb_w_;

    if (auto_init_)
    {
      ConfigureDevice();
    }

    const size_t stack_depth = param.task_stack_depth == 0 ? 1024 : param.task_stack_depth;
    thread_.Create(this, ThreadFunc, "ina228_thread", stack_depth,
                   LibXR::Thread::Priority::MEDIUM);
  }

  /**
   * @brief 监控回调：纯内存检查最近一次有效采样是否出现非有限浮点数，不执行任何寄存器读写。
   *        Monitor callback: check the latest valid sample in memory for non-finite
   *        values without performing any bus I/O.
   */
  void OnMonitor()
  {
    const Data snap = GetData();
    if (snap.valid &&
        (!std::isfinite(snap.shunt_voltage_v) || !std::isfinite(snap.bus_voltage_v) ||
         !std::isfinite(snap.current_a) || !std::isfinite(snap.power_w) ||
         (snap.has_die_temp && !std::isfinite(snap.die_temperature_c)) ||
         (snap.accumulators_valid &&
          (!std::isfinite(snap.energy_j) || !std::isfinite(snap.charge_c)))))
    {
      XR_LOG_WARN("INA228: non-finite sample detected.");
    }
  }

  /**
   * @brief 线程安全地读取最近一次采样或诊断结果副本。
   *        Return a thread-safe snapshot of the latest sample or diagnostic status.
   * @return 最近一次配置或采样结果副本。
   *         Copy of the latest setup or sampling state.
   */
  Data GetData() const
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    return data_;
  }

  /**
   * @return 最近一次配置仍有效时返回 true。样本有效性由 Data::valid 表示。
   *         True while configured. Check Data::valid for sample validity.
   */
  bool IsConfigured() const
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    return configured_;
  }

  /**
   * @brief 校验地址及器件标识，尝试配置一次并启动首轮转换。
   *        Check the address and IDs, attempt setup once and start conversion.
   * @return 全部操作成功时返回 true。失败原因见 GetData().status。
   *         True on success. GetData().status identifies a failure.
   */
  bool ConfigureDevice()
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    return ConfigureDeviceLocked();
  }

  /**
   * @brief 清零能量与电荷累加器。
   *        Clear the energy and charge accumulators.
   *
   * @return 已配置且读写 CONFIG 均成功时返回 true。
   *         True only for a configured device with successful CONFIG transactions.
   */
  bool ResetAccumulators()
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    if (!configured_)
    {
      return false;
    }
    uint16_t config = 0;
    if (!ReadReg16(REG_CONFIG, config) ||
        !WriteReg16(REG_CONFIG, static_cast<uint16_t>(config | CONFIG_RSTACC)) ||
        !WriteReg16(REG_CONFIG, static_cast<uint16_t>(config & ~CONFIG_RSTACC)))
    {
      return FailLocked(Status::I2C_ERROR);
    }
    return true;
  }

 private:
  static constexpr uint8_t REG_CONFIG = 0x00;
  static constexpr uint8_t REG_ADC_CONFIG = 0x01;
  static constexpr uint8_t REG_SHUNT_CAL = 0x02;
  static constexpr uint8_t REG_SHUNT_VOLTAGE = 0x04;
  static constexpr uint8_t REG_BUS_VOLTAGE = 0x05;
  static constexpr uint8_t REG_DIE_TEMP = 0x06;
  static constexpr uint8_t REG_CURRENT = 0x07;
  static constexpr uint8_t REG_POWER = 0x08;
  static constexpr uint8_t REG_ENERGY = 0x09;
  static constexpr uint8_t REG_CHARGE = 0x0A;
  static constexpr uint8_t REG_DIAG_ALRT = 0x0B;
  static constexpr uint8_t REG_MANUFACTURER_ID = 0x3E;
  static constexpr uint8_t REG_DEVICE_ID = 0x3F;

  static constexpr uint16_t CONFIG_ADCRANGE = 1u << 4;
  static constexpr uint16_t CONFIG_RSTACC = 1u << 14;
  static constexpr uint16_t DIAG_ALRT_ENERGYOF = 1u << 11;
  static constexpr uint16_t DIAG_ALRT_CHARGEOF = 1u << 10;
  static constexpr uint16_t DIAG_ALRT_MATHOF = 1u << 9;
  static constexpr uint16_t DIAG_ALRT_CNVRF = 1u << 1;
  static constexpr uint16_t DIAG_ALRT_MEMSTAT = 1u << 0;
  static constexpr uint16_t ADC_CONTINUOUS_BUS_SHUNT = 0xB000;
  static constexpr uint16_t ADC_TRIGGERED_BUS_SHUNT = 0x3000;
  static constexpr uint16_t ADC_ENABLE_TEMP = 1u << 14;
  static constexpr uint16_t SHUNT_CALIBRATION_DEFAULT = 0x1000;

  static constexpr float BUS_VOLTAGE_LSB_V = 195.3125e-6f;

  static void ThreadFunc(INA228* self)
  {
    while (true)
    {
      bool should_publish = false;
      Data published{};
      uint32_t sleep_ms = 10u;
      {
        LibXR::Mutex::LockGuard lock(self->mutex_);
        sleep_ms = self->PollStepLocked(should_publish, published);
      }
      if (should_publish)
      {
        self->topic_data_.Publish(published);
      }
      LibXR::Thread::Sleep(std::max<uint32_t>(1u, sleep_ms));
    }
  }

  uint32_t PollStepLocked(bool& should_publish, Data& published)
  {
    const uint32_t now = NowMs();
    if (!configured_)
    {
      if (!auto_init_)
      {
        return std::clamp<uint32_t>(sample_interval_ms_, 5u, 50u);
      }
      const uint32_t elapsed = now - last_attempt_ms_;
      if (elapsed < retry_interval_ms_)
      {
        return std::clamp<uint32_t>(retry_interval_ms_ - elapsed, 1u, 50u);
      }
      if (!ConfigureDeviceLocked())
      {
        if (!io_failed_)
        {
          io_failed_ = true;
          XR_LOG_WARN("INA228: setup failed (status=%u).",
                      static_cast<unsigned>(data_.status));
        }
        should_publish = true;
        published = data_;
        return std::clamp<uint32_t>(retry_interval_ms_, 1u, 50u);
      }
      io_failed_ = false;
      return pending_ ? 2u : std::clamp<uint32_t>(sample_interval_ms_, 1u, 50u);
    }

    // 单次转换已启动时短周期轮询就绪标志，间隔只限制下一次触发。
    // Poll an outstanding conversion promptly; only starts are rate-limited.
    if (!pending_)
    {
      const uint32_t elapsed = now - last_sample_ms_;
      if (elapsed < sample_interval_ms_)
      {
        return std::clamp<uint32_t>(sample_interval_ms_ - elapsed, 1u, 50u);
      }
      if (triggered_)
      {
        if (!WriteReg16(REG_ADC_CONFIG, adc_config_))
        {
          FailLocked(Status::I2C_ERROR);
          if (!io_failed_)
          {
            io_failed_ = true;
            XR_LOG_WARN("INA228: trigger write failed.");
          }
          should_publish = true;
          published = data_;
          return std::clamp<uint32_t>(retry_interval_ms_, 1u, 50u);
        }
        pending_ = true;
        last_sample_ms_ = NowMs();
        return 2u;
      }
      last_sample_ms_ = now;
    }

    Data sample{};
    sample.status = ReadAll(sample);
    sample.timestamp_ms = NowMs();
    if (triggered_ && sample.timestamp_ms - last_sample_ms_ >= conversion_timeout_ms_ &&
        (sample.status == Status::NOT_READY || sample.status == Status::OK))
    {
      sample.status = Status::CONVERSION_TIMEOUT;
    }
    pending_ = triggered_ && sample.status == Status::NOT_READY;
    if (sample.status == Status::I2C_ERROR || sample.status == Status::MEMORY_ERROR ||
        sample.status == Status::CONVERSION_TIMEOUT)
    {
      FailLocked(sample.status, sample.diag_alert);
      if (!io_failed_)
      {
        io_failed_ = true;
        XR_LOG_WARN("INA228: readout failed (status=%u).",
                    static_cast<unsigned>(sample.status));
      }
      should_publish = true;
      published = data_;
      return std::clamp<uint32_t>(retry_interval_ms_, 1u, 50u);
    }

    io_failed_ = false;
    sample.valid = sample.status == Status::OK;
    sample.accumulators_valid = sample.valid && !triggered_;
    data_ = sample;
    should_publish = true;
    published = data_;
    if (pending_)
    {
      return 2u;
    }
    const uint32_t spent = sample.timestamp_ms - last_sample_ms_;
    const uint32_t remain =
        (spent < sample_interval_ms_) ? (sample_interval_ms_ - spent) : 1u;
    return std::clamp<uint32_t>(remain, 1u, 50u);
  }

  bool ConfigureDeviceLocked()
  {
    uint16_t manufacturer = 0;
    uint16_t device = 0;
    if (!device_)
    {
      return FailLocked(Status::DEVICE_MISMATCH);
    }
    if (!ReadReg16(REG_MANUFACTURER_ID, manufacturer) ||
        !ReadReg16(REG_DEVICE_ID, device))
    {
      return FailLocked(Status::I2C_ERROR);
    }
    if (manufacturer != 0x5449u || (device & 0xFFF0u) != 0x2280u)
    {
      return FailLocked(Status::DEVICE_MISMATCH);
    }
    // 写入 ADC_CONFIG 会启动转换，因此先配置校准寄存器。
    // Write calibration before ADC_CONFIG starts the first conversion.
    if (!WriteReg16(REG_CONFIG, adcrange_div4_ ? CONFIG_ADCRANGE : 0u) ||
        !WriteReg16(REG_SHUNT_CAL, SHUNT_CALIBRATION_DEFAULT) ||
        !WriteReg16(REG_ADC_CONFIG, adc_config_))
    {
      return FailLocked(Status::I2C_ERROR);
    }
    configured_ = true;
    pending_ = triggered_;
    last_sample_ms_ = NowMs();
    data_ = {};
    return true;
  }

  static constexpr uint16_t BuildAdcConfig(const Param& param)
  {
    // ADC_CONFIG[15:0] = MODE | VBUSCT | VSHCT | VTCT | AVG (TI INA228, Table 7-6).
    return static_cast<uint16_t>(
        (param.triggered ? ADC_TRIGGERED_BUS_SHUNT : ADC_CONTINUOUS_BUS_SHUNT) |
        (param.sample_die_temp ? ADC_ENABLE_TEMP : 0u) |
        ((static_cast<uint16_t>(param.bus_conv_time) & 7u) << 9) |
        ((static_cast<uint16_t>(param.shunt_conv_time) & 7u) << 6) |
        ((static_cast<uint16_t>(param.temp_conv_time) & 7u) << 3) |
        (static_cast<uint16_t>(param.averaging) & 7u));
  }

  static uint32_t NowMs()
  {
    return static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
  }

  static constexpr uint32_t Timeout(uint32_t ms)
  {
    return ms == 0u || ms == UINT32_MAX ? 50u : ms;
  }

  bool FailLocked(Status reason, uint16_t diag_alert = 0)
  {
    configured_ = false;
    pending_ = false;
    last_attempt_ms_ = NowMs();
    data_ = {};
    data_.timestamp_ms = last_attempt_ms_;
    data_.status = reason;
    data_.diag_alert = diag_alert;
    return false;
  }

  static int32_t SignExtend20(uint32_t val)
  {
    if ((val & (1u << 19)) != 0u)
    {
      return static_cast<int32_t>(val | 0xFFF00000u);
    }
    return static_cast<int32_t>(val);
  }

  static int64_t SignExtend40(uint64_t val)
  {
    if ((val & (1ULL << 39)) != 0ULL)
    {
      return static_cast<int64_t>(val | 0xFFFFFF0000000000ULL);
    }
    return static_cast<int64_t>(val);
  }

  bool ReadReg16(uint8_t reg, uint16_t& out)
  {
    uint8_t raw[2] = {};
    if (device_->read_(reg, LibXR::RawData(raw, sizeof(raw))) !=
        LibXR::ErrorCode::OK)
    {
      return false;
    }

    out = static_cast<uint16_t>((static_cast<uint16_t>(raw[0]) << 8) | raw[1]);
    return true;
  }

  bool WriteReg16(uint8_t reg, uint16_t value)
  {
    uint8_t raw[2] = {
        static_cast<uint8_t>(value >> 8),
        static_cast<uint8_t>(value & 0xFFu),
    };
    return device_->write_(reg, LibXR::ConstRawData(raw, sizeof(raw))) ==
           LibXR::ErrorCode::OK;
  }

  bool ReadReg24(uint8_t reg, uint32_t& out)
  {
    uint8_t raw[3] = {};
    if (device_->read_(reg, LibXR::RawData(raw, sizeof(raw))) !=
        LibXR::ErrorCode::OK)
    {
      return false;
    }

    out = (static_cast<uint32_t>(raw[0]) << 16) | (static_cast<uint32_t>(raw[1]) << 8) |
          static_cast<uint32_t>(raw[2]);
    return true;
  }

  bool ReadReg40(uint8_t reg, uint64_t& out)
  {
    uint8_t raw[5] = {};
    if (device_->read_(reg, LibXR::RawData(raw, sizeof(raw))) !=
        LibXR::ErrorCode::OK)
    {
      return false;
    }

    out = (static_cast<uint64_t>(raw[0]) << 32) | (static_cast<uint64_t>(raw[1]) << 24) |
          (static_cast<uint64_t>(raw[2]) << 16) | (static_cast<uint64_t>(raw[3]) << 8) |
          static_cast<uint64_t>(raw[4]);
    return true;
  }

  bool ReadSigned20(uint8_t reg, int32_t& out)
  {
    uint32_t raw = 0;
    if (!ReadReg24(reg, raw))
    {
      return false;
    }

    // 20 位数据左对齐，低 4 位为保留位。
    // The 20-bit result is left-aligned with four reserved low bits.
    out = SignExtend20(raw >> 4);
    return true;
  }

  Status ReadAll(Data& out)
  {
    out.has_die_temp = (adc_config_ & ADC_ENABLE_TEMP) != 0u;
    uint16_t diag_alrt = 0;
    int32_t raw_shunt = 0;
    int32_t raw_bus = 0;
    int32_t raw_current = 0;
    uint32_t raw_power = 0;
    uint16_t raw_temp = 0;
    uint64_t raw_energy = 0;
    uint64_t raw_charge = 0;

    if (!ReadReg16(REG_DIAG_ALRT, diag_alrt))
    {
      return Status::I2C_ERROR;
    }
    out.diag_alert = diag_alrt;
    if ((diag_alrt & DIAG_ALRT_MEMSTAT) == 0u)
    {
      return Status::MEMORY_ERROR;
    }
    if ((diag_alrt & DIAG_ALRT_MATHOF) != 0u)
    {
      return Status::MATH_OVERFLOW;
    }
    if ((diag_alrt & DIAG_ALRT_CNVRF) == 0u)
    {
      return Status::NOT_READY;
    }

    if (!ReadSigned20(REG_SHUNT_VOLTAGE, raw_shunt) ||
        !ReadSigned20(REG_BUS_VOLTAGE, raw_bus) ||
        !ReadSigned20(REG_CURRENT, raw_current) || !ReadReg24(REG_POWER, raw_power) ||
        (out.has_die_temp && !ReadReg16(REG_DIE_TEMP, raw_temp)) ||
        (!triggered_ &&
         (!ReadReg40(REG_ENERGY, raw_energy) || !ReadReg40(REG_CHARGE, raw_charge))))
    {
      return Status::I2C_ERROR;
    }

    out.shunt_voltage_v = static_cast<float>(raw_shunt) * shunt_voltage_lsb_v_;
    out.bus_voltage_v = static_cast<float>(raw_bus) * BUS_VOLTAGE_LSB_V;
    out.current_a = static_cast<float>(raw_current) * current_lsb_a_;
    out.power_w = static_cast<float>(raw_power) * power_lsb_w_;
    out.energy_j = static_cast<float>(raw_energy) * energy_lsb_j_;
    out.charge_c = static_cast<float>(SignExtend40(raw_charge)) * current_lsb_a_;
    out.die_temperature_c = static_cast<float>(static_cast<int16_t>(raw_temp)) / 128.0f;

    // 读取累加器会清除溢出标志，使用读取前保存的诊断值。
    // Reading the counters clears their overflow flags. Use the saved diagnostic word.
    if (!triggered_ && (diag_alrt & DIAG_ALRT_ENERGYOF) != 0u)
    {
      return Status::ENERGY_OVERFLOW;
    }
    if (!triggered_ && (diag_alrt & DIAG_ALRT_CHARGEOF) != 0u)
    {
      return Status::CHARGE_OVERFLOW;
    }
    return Status::OK;
  }

  const bool adcrange_div4_;
  const uint16_t adc_config_;
  const uint32_t sample_interval_ms_;
  const bool auto_init_;
  const uint32_t retry_interval_ms_;
  const bool triggered_;
  const uint32_t conversion_timeout_ms_;
  bool configured_ = false;
  bool pending_ = false;
  bool io_failed_ = false;
  uint32_t last_attempt_ms_ = 0;
  uint32_t last_sample_ms_ = 0;

  float shunt_voltage_lsb_v_;
  float current_lsb_a_;
  float power_lsb_w_;
  float energy_lsb_j_;

  mutable LibXR::Mutex mutex_;
  Data data_;
  LibXR::Topic topic_data_;

  std::optional<INA228Detail::DeviceAccess> device_;
  LibXR::Thread thread_;
};
