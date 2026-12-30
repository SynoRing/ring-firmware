board_runner_args(jlink "--device=nRF54L15_M33" "--speed=4000")
# pyocd names the whole family "nrf54l". 1 MHz is the SWD clock used with the
# DAPLink (CMSIS-DAP) probe, the same as in tools/ringfw.
board_runner_args(pyocd "--target=nrf54l" "--frequency=1000000")
include(${ZEPHYR_BASE}/boards/common/nrfutil.board.cmake)
include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
include(${ZEPHYR_BASE}/boards/common/pyocd.board.cmake)
