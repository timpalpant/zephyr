# SPDX-License-Identifier: Apache-2.0

board_runner_args(uf2 "--board-id=Seeed-XIAO-CH32X035-v1.0")

include(${ZEPHYR_BASE}/boards/common/uf2.board.cmake)
include(${ZEPHYR_BASE}/boards/common/wlink.board.cmake)
