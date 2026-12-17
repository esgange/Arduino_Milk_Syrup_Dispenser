#pragma once
#include <stdint.h>

// Barns installation. Override with compiler -D flags or change here.
// This assembled master connects MAX485 DI to D0 and RO to D1.
// Set to 0 on a board with the usual D1 TX / D0 RX connections.
#ifndef RS485_TX_ON_D0
#define RS485_TX_ON_D0 1
#endif
// BENCH_MODE=1 selects 9600 baud and disables appliance commands.
#ifndef BENCH_MODE
#define BENCH_MODE 0
#endif
#ifndef MODBUS_BAUD
#define MODBUS_BAUD (BENCH_MODE ? 9600UL : 19200UL)
#endif
#ifndef ENABLE_MODBUS_WRITES
#define ENABLE_MODBUS_WRITES 0  // Raw FC05/06, independent of the appliance API
#endif
#ifndef ENABLE_APPLIANCE_CONTROL
#define ENABLE_APPLIANCE_CONTROL (!BENCH_MODE)
#endif
#ifndef READ_RETRIES
#define READ_RETRIES 0
#endif
#ifndef DEBUG_FRAMES
#define DEBUG_FRAMES 0
#endif
#ifndef CAN_LOOPBACK
#define CAN_LOOPBACK 0
#endif
#ifndef CAN_OSC_MHZ
#define CAN_OSC_MHZ 8
#endif
#ifndef CAN_KBPS
#define CAN_KBPS 500
#endif

namespace gw {
constexpr uint8_t MaxRequestBytes = 27;
constexpr uint8_t CanCs = 8, CanInt = 2, Direction = 4;
constexpr uint32_t SpiClock = 4000000UL, UsbBaud = 115200UL;
constexpr uint16_t RequestId = 0x200, ResponseId = 0x201;
constexpr uint8_t Mega = 1, Wand = 2;
constexpr uint32_t ResponseMs = 200, LateGuardMs = 200, DriverEnableUs = 10;
constexpr uint32_t CanRecoveryMs = 1000, CanTxMs = 100, FragmentMs = 350;
constexpr uint32_t LineMs = 2000;
// Zero disables background traffic. Positive values poll accepted jobs only.
#ifndef ACTIVE_POLL_MS
#define ACTIVE_POLL_MS 0
#endif
constexpr uint32_t PollMs = ACTIVE_POLL_MS;
constexpr uint32_t GapUs = MODBUS_BAUD > 19200UL ? 1750UL :
    (38500000UL + MODBUS_BAUD - 1) / MODBUS_BAUD;
constexpr uint32_t FrameGapUs = MODBUS_BAUD > 19200UL ? 750UL :
    (16500000UL + MODBUS_BAUD - 1) / MODBUS_BAUD;
static_assert(RequestId != ResponseId && RequestId <= 0x7ff && ResponseId <= 0x7ff, "CAN IDs");
static_assert(Mega && Wand && Mega <= 247 && Wand <= 247 && Mega != Wand, "Slave IDs");
static_assert(CAN_OSC_MHZ == 8 || CAN_OSC_MHZ == 16, "MCP2515 crystal");
static_assert(CAN_KBPS == 125 || CAN_KBPS == 250 || CAN_KBPS == 500, "CAN bitrate");
static_assert(READ_RETRIES >= 0 && READ_RETRIES <= 10, "Retry count");
static_assert(!PollMs || PollMs >= 100, "Limit active polling to 10 Hz");
}
