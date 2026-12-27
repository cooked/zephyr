# SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
# SPDX-License-Identifier: Apache-2.0

board_runner_args(jlink "--device=XMC4800-2048")
board_runner_args(openocd "--cmd-reset-halt=xmc4xxx_reset_halt")
board_runner_args(openocd "--cmd-reset-run=xmc4xxx_reset_run")

include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
include(${ZEPHYR_BASE}/boards/common/openocd.board.cmake)
