# Copyright (c) Arduino s.r.l. and/or its affiliated companies
# SPDX-License-Identifier: Apache-2.0

board_runner_args(jlink "--device=PIC32CK2051SG" "--speed=4000")

include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
