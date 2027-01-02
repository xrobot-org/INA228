# INA228

德州仪器 INA228 数字功率监测芯片（I2C）驱动模块 / Driver Module for the Texas Instruments INA228 digital power monitor over I2C

## 1. 模块作用 / Purpose

INA228 通过 I2C 配置芯片，在独立的 `MEDIUM` 优先级采样线程（`ina228_thread`）中读取分流电压、总线电压、电流、功率和可选的芯片温度，并将测量结果和诊断状态发布到 Topic。`OnMonitor()` 仅对最近采样结果做纯内存有限值检查，不访问 I2C 总线。默认连续转换，芯片同时累计能量和电荷。单次触发模式适用于需要逐轮读取同一组寄存器的场景。

`auto_init` 为 `true` 时，构造函数尝试一次配置。模块先检查 7 位地址、厂商 ID（`0x5449`）和器件 ID（高 12 位为 `0x228`），匹配后依次写入 `CONFIG`、`SHUNT_CAL`（`0x1000`）和 `ADC_CONFIG`，最后一次写入启动首轮转换。失败后，采样线程按 `retry_interval_ms` 自动重试。手动模式下，构造函数不访问总线，调用方负责配置及重试，配置成功后采样线程自动按周期读取。

- **连续转换**（`triggered = false`）默认写入 `0xFB68`。芯片持续更新各通道。采样线程按 `sample_interval_ms` 检查转换完成标志 `CNVRF`，就绪后读取测量值和硬件累计值。读取较慢时，中间结果可能被覆盖，分次读取的寄存器也可能来自不同轮次。
- **单次触发**（`triggered = true`）在其他参数取默认值时写入 `0x7B68`。采样线程在单次转换进行期间以 2 ms 短周期轮询 `CNVRF`，读完本轮并满足最小触发间隔后启动下一轮。各通道依次转换，读出期间结果保持稳定。芯片的能量和电荷累计在该模式下无效。

模块提供以下公共方法（均由内部 `LibXR::Mutex` 保护，可跨线程调用）。

- `void OnMonitor()` 由 XRobot 监控循环调用，纯内存检查最近一次有效采样是否出现非有限浮点数，不执行任何寄存器读写。
- `Data GetData() const` 返回最近采样或诊断状态的线程安全副本。
- `bool IsConfigured() const` 返回当前配置是否有效。配置成功后仍需等待首个有效样本。
- `bool ConfigureDevice()` 尝试配置一次，成功返回 `true` 并将缓存置为 `NOT_READY`，失败原因见 `GetData().status`。
- `bool ResetAccumulators()` 在已配置时通过 `CONFIG.RSTACC` 清零硬件累加器。读写成功返回 `true`，缓存由下一次采样更新。未配置时返回 `false`。

INA228 configures the chip over I2C and uses a dedicated `MEDIUM`-priority sampling thread (`ina228_thread`) to read shunt voltage, bus voltage, current, power and optional die temperature, publishing measurements and diagnostics to a Topic. `OnMonitor()` performs a pure in-memory finite-value check without touching the I2C bus. Continuous conversion is the default and includes hardware energy and charge totals. Single-shot mode keeps the results of one round stable during readout.

With `auto_init` enabled, the constructor attempts setup once. The module checks the 7-bit address, manufacturer ID (`0x5449`) and upper 12 bits of the device ID (`0x228`) before writing `CONFIG`, `SHUNT_CAL` (`0x1000`) and `ADC_CONFIG` in that order. The last write starts the first conversion. After a failure, the sampling thread retries at `retry_interval_ms` intervals. In manual mode the constructor leaves the bus idle and the caller handles setup and retries; once configured, the sampling thread polls automatically.

- **Continuous conversion** (`triggered = false`) uses `0xFB68` by default. The chip keeps updating its channels. The sampling thread checks the conversion-ready flag `CNVRF` at `sample_interval_ms` intervals and reads the results and hardware totals when ready. Slow polling can skip results. Separate reads can span conversion rounds.
- **Single-shot conversion** (`triggered = true`) uses `0x7B68` with the other defaults. The sampling thread polls `CNVRF` every 2 ms while a conversion is pending, and starts the next round once readout finishes and the minimum trigger interval elapses. Channels convert sequentially and the results stay stable during readout. Hardware energy and charge totals are invalid in this mode.

The Module provides the following thread-safe public methods (serialized internally by `LibXR::Mutex`).

- `void OnMonitor()` checks the latest valid sample in memory for non-finite values in the XRobot monitor loop without performing any bus I/O.
- `Data GetData() const` returns a thread-safe snapshot of the latest measurement or diagnostic status.
- `bool IsConfigured() const` reports the configuration state. The first valid sample follows successful setup.
- `bool ConfigureDevice()` attempts setup once. Success returns `true` and sets the cached result to `NOT_READY`. On failure, `GetData().status` reports the cause.
- `bool ResetAccumulators()` clears the hardware totals through `CONFIG.RSTACC` on a configured device. It returns `true` on successful I2C transactions and `false` if unconfigured. The next sample updates the cache.

## 2. 采样数据 / Sample Data

`INA228::Data` 中的测量字段仅在 `valid` 为 `true` 时使用。温度和累计值还需检查各自的有效标志。

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `shunt_voltage_v` | `float` | 带符号分流电压，单位 V |
| `bus_voltage_v` | `float` | 总线电压，单位 V |
| `current_a` | `float` | 带符号电流，单位 A |
| `power_w` | `float` | 芯片 `POWER` 寄存器的无符号功率，单位 W |
| `energy_j` | `float` | 复位或清零以来累计的无符号能量，单位 J |
| `charge_c` | `float` | 复位或清零以来累计的带符号电荷，单位 C |
| `die_temperature_c` | `float` | 芯片结温，单位 °C |
| `timestamp_ms` | `uint32_t` | 读取结束或出错时的 `LibXR::Timebase` 毫秒值 |
| `valid` | `bool` | 仅 `status == INA228::Status::OK` 时为 `true` |
| `has_die_temp` | `bool` | 有效样本包含芯片温度 |
| `status` | `INA228::Status` | 配置或采样结果，初始为 `NOT_READY` |
| `diag_alert` | `uint16_t` | 本轮读取的原始 `DIAG_ALRT`，未读到时为 0 |
| `accumulators_valid` | `bool` | 仅连续模式的有效样本可使用 `energy_j` 和 `charge_c` |

Use the measurement fields of `INA228::Data` when `valid` is `true`. Check the additional flags for temperature and hardware totals.

| Field | Type | Meaning |
| --- | --- | --- |
| `shunt_voltage_v` | `float` | Signed shunt voltage in V |
| `bus_voltage_v` | `float` | Bus voltage in V |
| `current_a` | `float` | Signed current in A |
| `power_w` | `float` | Unsigned power from the device's `POWER` register in W |
| `energy_j` | `float` | Unsigned energy since reset or accumulator clear in J |
| `charge_c` | `float` | Signed charge since reset or accumulator clear in C |
| `die_temperature_c` | `float` | Die temperature in °C |
| `timestamp_ms` | `uint32_t` | `LibXR::Timebase` milliseconds at read completion or failure |
| `valid` | `bool` | True only for `INA228::Status::OK` |
| `has_die_temp` | `bool` | Die temperature is included in the valid sample |
| `status` | `INA228::Status` | Configuration or sampling result, initially `NOT_READY` |
| `diag_alert` | `uint16_t` | Raw `DIAG_ALRT` for this round, zero when unavailable |
| `accumulators_valid` | `bool` | Energy and charge are usable only in valid continuous samples |

### 2.1 采样状态 / Sample Status

| `INA228::Status` | 含义与处理 | Meaning and handling |
| --- | --- | --- |
| `NOT_READY` | 尚无完成的转换，等待下次轮询 | No complete result yet. Poll again. |
| `OK` | 读取成功，可使用有效字段 | Readout succeeded. Use the valid fields. |
| `I2C_ERROR` | 总线读写失败，需重新配置 | I2C transfer failed. Reconfigure. |
| `DEVICE_MISMATCH` | 地址或 ID 不匹配，停止写入 | Address or ID mismatch. No configuration writes. |
| `MEMORY_ERROR` | `MEMSTAT` 为 0，需重新配置 | Trim checksum failed. Reconfigure. |
| `MATH_OVERFLOW` | 芯片内部运算溢出，丢弃本次样本 | Arithmetic overflow. Discard the sample. |
| `ENERGY_OVERFLOW` | 连续模式下能量累计溢出 | Energy overflow in continuous mode. |
| `CHARGE_OVERFLOW` | 连续模式下电荷累计溢出 | Charge overflow in continuous mode. |
| `CONVERSION_TIMEOUT` | 单次触发至读完达到时限，需重新配置 | Single-shot deadline reached by read completion. Reconfigure. |

`NOT_READY` 不参与积分，也不刷新最近有效样本的时间。溢出时配置仍然有效，`diag_alert` 保留读取累加器前的诊断标志。应用累计跨越溢出或硬件清零时，需要重新建立累计基准。配置失败、通信错误、校验失败和单次转换超时会使 `IsConfigured()` 返回 `false`。

Skip `NOT_READY` when integrating or updating the last valid sample time. Overflow leaves the configuration active. `diag_alert` retains the flags read before the counters. Establish a new baseline after overflow or a hardware clear. Setup failure, communication failure, checksum failure and single-shot timeout clear the configured state.

### 2.2 量纲换算 / Scale Factors

`SHUNT_CAL` 固定为 `0x1000`。总线电压的最低有效位（LSB）为 195.3125 µV，温度为 1/128 °C。电流 LSB 等于分流电压 LSB 除以实际分流电阻。以 5 mΩ 分流电阻为例，两档量程的换算如下。

With `SHUNT_CAL` fixed at `0x1000`, the bus voltage step is 195.3125 µV and the temperature step is 1/128 °C. Divide the shunt voltage step by the actual shunt resistance to obtain the current step. The table uses a 5 mΩ shunt.

| `adcrange_div4` | 量程 / Range | 分流电压 / Shunt LSB | 电流 / Current LSB | 功率 / Power LSB | 能量 / Energy LSB | 电荷 / Charge LSB |
| --- | --- | --- | --- | --- | --- | --- |
| `false` | ±163.84 mV | 312.5 nV | 62.5 µA | 200 µW | 3.2 mJ | 62.5 µC |
| `true` | ±40.96 mV | 78.125 nV | 15.625 µA | 50 µW | 0.8 mJ | 15.625 µC |

功率、能量和电荷的 LSB 数值分别为以 A 表示的电流 LSB 的 3.2、51.2 和 1 倍，对应单位为 W、J 和 C。双向计量时，应用可用 `bus_voltage_v * current_a` 计算带符号功率并按时间积分。

For a current LSB in A, multiply its numeric value by 3.2, 51.2 and 1 for the power, energy and charge steps in W, J and C respectively. For bidirectional metering, the application can integrate signed power computed as `bus_voltage_v * current_a`.

## 3. 构造接口 / Constructor

```cpp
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
                             .task_stack_depth = 1024});
```

依赖参数 `i2c` 是 BSP 通过 `XR_REGISTER` 注册的 `LibXR::I2C` 总线。总线的生命周期须覆盖模块实例。

`INA228::Param` 保留原有六个字段的顺序，后续字段均有默认值。以下为构造函数省略 `param` 时使用的配置。

- `i2c_addr` 为 7 位地址，范围 `0x40` 至 `0x4F`，默认 64（`0x40`），不含读写位。
- `shunt_resistor_uohm` 为实际分流电阻，单位 µΩ，默认 5000（5 mΩ），0 按 5000 处理。
- `adcrange_div4` 默认 `false`，量程见第 2.2 节。
- `sample_interval_ms` 为连续模式下两次轮询或单次模式下两次触发的最小间隔，默认 100 ms，0 按 1 ms 处理。
- `data_topic_name` 为发布测量结果的 Topic 名称，默认 `"ina228_data"`。
- `auto_init` 默认 `true`。设为 `false` 后，首次采样及故障恢复均需调用方执行 `ConfigureDevice()`。
- `averaging` 为所有启用通道的硬件平均次数，默认 `AVG_1`。
- `bus_conv_time`、`shunt_conv_time`、`temp_conv_time` 分别为总线电压、分流电压、芯片温度的单次转换时间，默认均为 `US_1052`。
- `sample_die_temp` 默认 `true`。设为 `false` 后，模块关闭温度转换并跳过温度寄存器读取。
- `i2c_timeout_ms` 为传给 LibXR 每次阻塞读写操作的超时，默认 50 ms，0 或 `UINT32_MAX` 按 50 ms 处理。
- `retry_interval_ms` 为自动配置失败或失效后的重试间隔，默认 1000 ms，0 按 1 ms 处理。
- `triggered` 默认 `false`，设为 `true` 选择单次触发。
- `conversion_timeout_ms` 为单次触发到读完的时限，默认 15000 ms，0 按 15000 ms 处理。达到时限时，即使刚读到就绪数据，该样本也会被丢弃。
- `task_stack_depth` 为采样线程 `ina228_thread` 的栈深度，默认 `1024`，0 按 `1024` 处理。

The `i2c` dependency is a `LibXR::I2C` bus registered by the BSP with `XR_REGISTER`. The bus must outlive the module instance.

`INA228::Param` preserves the order of the original six fields. The remaining fields have default initializers. Omitting `param` selects the following constructor defaults.

- `i2c_addr` is the 7-bit device address from `0x40` to `0x4F` without the R/W bit. It defaults to 64 (`0x40`).
- `shunt_resistor_uohm` is the actual shunt resistance in µΩ. The default and the fallback for zero are 5000 (5 mΩ).
- `adcrange_div4` defaults to `false`. Section 2.2 lists both ranges.
- `sample_interval_ms` sets the minimum interval between continuous polls or single-shot triggers. It defaults to 100 ms. Zero selects 1 ms.
- `data_topic_name` names the output Topic and defaults to `"ina228_data"`.
- `auto_init` defaults to `true`. When disabled, the caller invokes `ConfigureDevice()` before sampling and after loss of configuration.
- `averaging` sets the hardware averaging count for all enabled channels. It defaults to `AVG_1`.
- `bus_conv_time`, `shunt_conv_time` and `temp_conv_time` select the individual bus voltage, shunt voltage and die temperature conversion times. Each defaults to `US_1052`.
- `sample_die_temp` defaults to `true`. Disabling it skips both temperature conversion and register readout.
- `i2c_timeout_ms` supplies the timeout for each blocking LibXR operation. The default is 50 ms. Zero and `UINT32_MAX` select 50 ms.
- `retry_interval_ms` sets the automatic retry interval after setup fails or configuration is lost. It defaults to 1000 ms. Zero selects 1 ms.
- `triggered` defaults to `false`. Set it to `true` for single-shot conversion.
- `conversion_timeout_ms` covers the time from a single-shot trigger through readout. The default and the fallback for zero are 15000 ms. A result read at or after the deadline is discarded even if ready.
- `task_stack_depth` sets the stack depth of the `ina228_thread` sampling thread. The default and the fallback for zero are `1024`.

| 类型 / Type | 可选值 / Values |
| --- | --- |
| `INA228::Averaging` | `AVG_1`, `AVG_4`, `AVG_16`, `AVG_64`, `AVG_128`, `AVG_256`, `AVG_512`, `AVG_1024` |
| `INA228::ConversionTime` | `US_50`, `US_84`, `US_150`, `US_280`, `US_540`, `US_1052`, `US_2074`, `US_4120` |

一轮标称转换时间等于启用通道的转换时间之和乘以平均次数。默认三通道为 3.156 ms，选择 `AVG_16` 后为 50.496 ms。此时 50 ms 的单次转换时限过短，还需为轮询、任务调度和寄存器读取预留时间。

The nominal round time is the sum of the enabled channel times multiplied by the averaging count. The three default channels take 3.156 ms or 50.496 ms with `AVG_16`. A 50 ms single-shot deadline is too short in the latter case. Allow extra time for polling, scheduling and register reads.

## 4. Topic

| Topic | 方向 | 类型 | 说明 |
| --- | --- | --- | --- |
| `data_topic_name`（默认 `ina228_data`） | 发布 | `INA228::Data` | 功率监测采样及诊断状态，字段见第 2 节 |

构造和手动配置只更新内部状态。采样线程在读取完成、自动重试失败或触发写入失败时发布结果。等待采样间隔、重试成功或仅启动一次转换时不发布。一次触发后可能连续收到多个 `NOT_READY`。订阅端先检查 `status` 和 `valid`，避免使用无效字段。升级后需用同一版 `Data` 重新编译发布端和订阅端。

| Topic | Direction | Type | Meaning |
| --- | --- | --- | --- |
| `data_topic_name` (default `ina228_data`) | Publish | `INA228::Data` | Measurement and diagnostic status, fields in section 2 |

Construction and manual setup update internal state only. The sampling thread publishes after a read attempt, a failed automatic retry or a failed trigger write. Waiting for an interval, successfully retrying setup and starting a conversion produce no publication. Several `NOT_READY` messages can follow one trigger. Subscribers check `status` and `valid` before using the fields. Rebuild publishers and subscribers against the same `Data` definition after an upgrade.

## 5. 配置示例 / Configuration Example

### 5.1 连续转换 / Continuous Conversion

以下示例采用 `xrobot instance add xrobot-org/INA228` 生成的默认参数。`i2c1` 为 BSP 通过 `XR_REGISTER` 注册的 I2C 名称。

This example uses the defaults generated by `xrobot instance add xrobot-org/INA228`. The BSP registers `i2c1` with `XR_REGISTER`.

```yaml
modules:
  - module: xrobot-org/INA228
    id: ina228_0
    args:
      - i2c: i2c1
      - param:
          i2c_addr: 64
          shunt_resistor_uohm: 5000
          adcrange_div4: false
          sample_interval_ms: 100
          data_topic_name: "ina228_data"
          auto_init: true
          averaging: INA228::Averaging::AVG_1
          bus_conv_time: INA228::ConversionTime::US_1052
          shunt_conv_time: INA228::ConversionTime::US_1052
          temp_conv_time: INA228::ConversionTime::US_1052
          sample_die_temp: true
          i2c_timeout_ms: 50
          retry_interval_ms: 1000
          triggered: false
          conversion_timeout_ms: 15000
          task_stack_depth: 1024
```

### 5.2 单次触发 / Single-Shot Conversion

以下为同一实例的另一种配置，使用 500 µΩ 分流电阻，最小触发间隔 10 ms。配置成功即启动首轮转换，等待期间采样线程每 2 ms 检查 `CNVRF`，读到有效结果后再按触发间隔安排下一轮。该例的 `accumulators_valid` 始终为 `false`。

This alternative configuration uses a 500 µΩ shunt and a 10 ms minimum trigger interval. Setup starts the first conversion. The sampling thread checks `CNVRF` every 2 ms while the conversion is pending. After a successful read, the trigger interval governs the next start. In this example `accumulators_valid` remains `false`.

```yaml
modules:
  - module: xrobot-org/INA228
    id: ina228_0
    args:
      - i2c: i2c1
      - param:
          i2c_addr: 64
          shunt_resistor_uohm: 500
          adcrange_div4: false
          sample_interval_ms: 10
          data_topic_name: "ina228_data"
          auto_init: true
          averaging: INA228::Averaging::AVG_1
          bus_conv_time: INA228::ConversionTime::US_1052
          shunt_conv_time: INA228::ConversionTime::US_1052
          temp_conv_time: INA228::ConversionTime::US_1052
          sample_die_temp: true
          i2c_timeout_ms: 50
          retry_interval_ms: 1000
          triggered: true
          conversion_timeout_ms: 50
          task_stack_depth: 1024
```

### 5.3 旧配置迁移 / Migrating Existing Configurations

C++ 中原有六字段的 `INA228::Param` 聚合初始化仍可使用，新增字段取默认值。XRobot 1.0.2 要求 YAML 列出全部字段。BSP 切换到新版模块后，若 `User/xrobot.yaml` 仍缺少新增字段，在 BSP 根目录执行以下命令，补齐默认值并重新生成入口。

Existing six-field C++ aggregate initializers for `INA228::Param` use the defaults for the added fields. XRobot 1.0.2 requires all fields in YAML. Once the BSP has resolved the new module, run the following commands from the BSP root if `User/xrobot.yaml` omits newly added fields.

```sh
xrobot sync -c User/xrobot.yaml
xrobot gen -c User/xrobot.yaml
```

同步后默认仍为连续转换。原先依赖构造函数等待芯片就绪的代码，应在首次读取时检查 `IsConfigured()` 和 `GetData().valid`。使用手动初始化的调用方需要在配置失效后再次调用 `ConfigureDevice()`。

The synchronized configuration retains continuous conversion by default. Code that relied on construction waiting for the device should check `IsConfigured()` and `GetData().valid` before using the first result. Manual initialization requires another `ConfigureDevice()` call after configuration is lost.

## 6. 依赖与硬件 / Dependencies and Hardware

模块依赖 LibXR（需提供 `LibXR::Thread` 与 `LibXR::Mutex`），使用 C++20。硬件包括一片通过 I2C 连接的 INA228 和外部分流电阻。BSP 负责初始化 I2C 和时间基准，通过 `XR_REGISTER` 注册总线，并按后端要求配置总线超时。

模块使用 LibXR `I2CDevice`（`i2c.RegisterDevice()`）在构造时为合法地址注册一次设备，重试复用该句柄。注册本身不产生总线传输。设备句柄的 `i2c_timeout_ms` 只限制排队时间，传输开始后需等待底层操作结束。

采样线程独立执行周期读取，避免阻塞 `XRobotMain` 的监控循环。配置成功需要两次读取和三次写入。启用温度时，正常连续采样需要八次寄存器读取，单次模式需要六次，另有触发写入和每次未就绪轮询的一次诊断读取。关闭温度后每个有效样本少一次读取。

The Module requires LibXR (with `LibXR::Thread` and `LibXR::Mutex`) and C++20. Hardware consists of one INA228 connected over I2C and an external shunt resistor. The BSP initializes the bus and timebase, registers the bus and configures any backend-specific bus timeout.

The Module registers an `I2CDevice` handle via `i2c.RegisterDevice()` once during construction for valid addresses and reuses that handle across retries. Registration generates no bus traffic. With device handles, `i2c_timeout_ms` limits queueing time only; an active transfer waits for physical completion.

The dedicated sampling thread performs periodic readout without blocking the `XRobotMain` monitor loop. Successful setup uses two reads and three writes. With temperature enabled, a complete continuous read takes eight register reads. A single-shot result takes six, plus a trigger write and one diagnostic read per pending poll. Disabling temperature saves one read per valid sample.

[INA228 数据手册 / INA228 Data Sheet](https://www.ti.com/lit/ds/symlink/ina228.pdf)
