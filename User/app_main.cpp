// SPDX-License-Identifier: Apache-2.0
// XR-DAP-F103: a CMSIS-DAP v2 debug probe on STLINK-V2 style STM32F103 boards, built on
// LibXR. One USB full-speed Bulk v2 DAP interface with the XR vendor extension
// (multi-address access, pointer chains, probe-side sampling); the red/blue light on PA9
// shows the host state and DAP activity (see status_led.hpp).
//
// XR-DAP-F103：基于 LibXR、跑在 STLINK-V2 形态 STM32F103 板子上的 CMSIS-DAP v2 调试探针。
// 一个 USB 全速 Bulk v2 DAP 接口，带 XR 厂商扩展（多地址读写、指针链、探针端采样）；PA9
// 上的红蓝灯显示上位机状态和 DAP 活动（见 status_led.hpp）。

#include "app_main.h"

#include <cstdint>

#include "daplink_v2_profile_swd.hpp"
#include "debug/swd_general_gpio.hpp"
#include "libxr.hpp"
#include "main.h"
#include "probe_info.hpp"
#include "status_led.hpp"
#include "stm32_gpio.hpp"
#include "stm32_timebase.hpp"
#include "stm32_usb_fsdev.hpp"
#include "tick_timer.hpp"
#include "xrdap/activity/dap_activity.hpp"
#include "xrdap/light/status_light.hpp"

// chip_uid.hpp 和 f1_gpio.hpp 带进 CMSIS，要在 stm32_usb_fsdev.hpp 之后：CMSIS 的 USB
// 宏和命名空间 LibXR::USB 同名，stm32_usb_fsdev.hpp 读过这个宏之后取消它的定义。
// chip_uid.hpp and f1_gpio.hpp bring in CMSIS and have to come after stm32_usb_fsdev.hpp:
// the CMSIS USB macro has the name of the namespace LibXR::USB, and stm32_usb_fsdev.hpp
// undefines it once it has read it.
#include "chip_uid.hpp"
#include "f1_gpio.hpp"
#include "xrdap/probe/family.hpp"
#include "xrdap/session/executor.hpp"
#include "xrdap/vendor/dap_vendor.hpp"
#include "xrdap/vendor/reset_counting_usb.hpp"

namespace
{
using namespace XrDap;

constexpr uint16_t kDapPacketSize = 512;
constexpr uint8_t kDapPacketCount = 4;
// 本板 SWD 时钟的标定值，单位为 CPU 周期（XR_CLOCK_MODE 是系统时钟的 MHz 数，由
// CMake 设定）：依次为延时计数每加 1 给 SWCLK 周期增加的部分、有延时的周期的固定部分、
// 无延时的周期。libxr 据此选出最接近请求频率的延时计数。
// Calibration of the SWD clock on this board, in CPU cycles (XR_CLOCK_MODE is the
// system clock in MHz, set by CMake): what one step of the delay count adds to an
// SWCLK period, the fixed part of a delayed period, and a period without delay. libxr
// picks the step nearest to the requested rate from them.
constexpr uint32_t kCpuHz = XR_CLOCK_MODE * 1000000U;
constexpr LibXR::Debug::SwdGpioTiming kSwdTiming{9.0f, 16.9f, 11.4f};

constexpr uint8_t PinIndex(uint16_t mask) { return __builtin_ctz(mask); }
// SWCLK and SWDIO are PB13 and PB14 (CubeMX labels SWCLK / SWDIO).
using Swclk = F1Gpio<GPIOB_BASE, PinIndex(SWCLK_Pin)>;
using Swdio = F1Gpio<GPIOB_BASE, PinIndex(SWDIO_Pin)>;
using Swd =
    LibXR::Debug::SwdGeneralGPIO<Swclk, Swdio, LibXR::Debug::SwdIoDriveMode::PUSH_PULL,
                                 LibXR::STM32Timebase>;
using DapBase =
    LibXR::USB::DapLinkV2Class<Swd, kDapPacketSize, kDapPacketCount, kDapPacketSize>;

// 同时数 USB 总线复位的 DAP 类：计数变了，USB 上的连接（及其采样）就结束，因为上位机已
// 不在。
// The DAP class, also counting USB bus resets: a changed count ends a connection on USB
// (and its sampling), as the host is gone.
using UsbDap = ResetCountingUsb<DapBase>;

// FSDEV packet memory is 512 B: 8 B of BTABLE per endpoint, then 64 B per direction.
// The 64 passed with each buffer below is that packet memory share; the arrays are the
// LibXR slot memory in SRAM, two slots of one whole DAP packet each for EP1.
// LibXR endpoint slot memory must be aligned to HW_CACHE_LINE_SIZE.
constexpr size_t kFsPacket = 64;
alignas(LibXR::HW_CACHE_LINE_SIZE) uint8_t ep0_buffer[kFsPacket];
alignas(LibXR::HW_CACHE_LINE_SIZE) uint8_t ep1_dap_in[2 * kDapPacketSize];
alignas(LibXR::HW_CACHE_LINE_SIZE) uint8_t ep1_dap_out[2 * kDapPacketSize];
}  // namespace

extern "C" void app_main(void)
{
  static LibXR::STM32Timebase timebase;
  LibXR::PlatformInit();

  static Swclk swclk;
  static Swdio swdio;
  // nRESET (PB6) is open drain and released by MX_GPIO_Init: the board pulls the line
  // high, so the probe never resets the target unless the host asks for it.
  static LibXR::STM32GPIO nreset(NRST_GPIO_Port, NRST_Pin);
  static Swd swd(swclk, swdio, kCpuHz, kSwdTiming);

  static UsbDap dap(LibXR::USB::Endpoint::EPNumber::EP1,
                    LibXR::USB::Endpoint::EPNumber::EP1, swd, &nreset);
  static char serial[SerialBufferSize(kChipUidBytes)];
  FormatSerial(ChipUid(), kChipUidBytes, serial);
  SetProbeInfo(dap, {kProductName, kBoardName, serial, kFirmwareVersion});
  // USB is the only link: the connection ends on DAP_Disconnect and on a USB bus reset.
  static DapVendor vendor(swd);
  vendor.SetUsbResetSource(&dap.BusResets());
  static DapActivity activity;
  static Executor<UsbDap> exec(dap, vendor, activity);
  static Tim2TickTimer tick(vendor);

  static constexpr auto kStrings = LibXR::USB::DescriptorStrings::MakeLanguagePack(
      LibXR::USB::DescriptorStrings::Language::EN_US, kVendorName, kUsbProductName,
      kSerialPrefix);
  static LibXR::STM32USBDeviceDevFs usb(
      {{ep0_buffer, kFsPacket}, {ep1_dap_out, kFsPacket}},
      {{ep0_buffer, kFsPacket}, {ep1_dap_in, kFsPacket}},
      LibXR::USB::DeviceDescriptor::PacketSize0::SIZE_64, Family::kUsbVid,
      Family::kUsbPid, Family::kBcdF103, {&kStrings}, {{&dap}},
      {ChipUid(), kChipUidBytes});
  usb.Init(false);
  usb.Start(false);

  static StatusLed led;
  static Light::StatusLight light(
      static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()));
  // The main loop is the execution context: Run() steps USB, samples one frame when TIM2
  // counted a tick, and waits (woken by USB, or by the tick interrupt) when it has done
  // nothing.
  for (;;)
  {
    exec.Run(tick, 1);
    const auto now_ms = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
    const auto link = dap.IsInited() ? Light::Link::WIRED : Light::Link::NONE;
    led.Show(light.Update(link, Light::Setting::NONE, activity.Read(now_ms), now_ms));
  }
}
