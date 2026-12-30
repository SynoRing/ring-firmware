cmake_minimum_required(VERSION 3.20.0)

# Flash with pyocd by default: the board's default 'nrfutil' runner only supports
# SEGGER J-Link, not the CMSIS-DAP / DAPLink probe we use. Must be set before
# find_package(Zephyr) so board.cmake's board_set_flasher_ifnset() keeps it.
set(BOARD_FLASH_RUNNER pyocd)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(ring_firmware)

list(APPEND CMAKE_MODULE_PATH ${ZEPHYR_BASE}/modules/nanopb)
include(nanopb)

target_include_directories(app PRIVATE include)

zephyr_nanopb_sources(app proto/synoring.proto)
# Generated headers land in build/<dir>/proto/; expose that dir so sources can
# include "synoring.pb.h" without the proto/ prefix.
target_include_directories(app PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/proto)

target_sources(app PRIVATE src/main.c src/proto_io.c src/imu.c src/imu_fifo.c src/ble_service.c src/touch.c src/pmic.c)
target_sources(app PRIVATE src/devclock.c src/devinfo.c src/device_name.c)
target_sources(app PRIVATE src/stream_profile.c src/motion_gate.c src/imu_fifo.c)
target_sources(app PRIVATE src/power.c)
target_sources(app PRIVATE src/battery_warning.c src/battery_monitor.c src/battery_soc.c)
target_sources(app PRIVATE src/touch_tracker.c src/touch_mailbox.c src/touch_tx.c)
target_sources(app PRIVATE src/power_diagnostics.c src/power_diagnostics_core.c src/status_transport.c)
target_sources(app PRIVATE src/devlog.c src/brownout_trace.c)
target_sources(app PRIVATE src/recovery.c src/recovery_core.c)
