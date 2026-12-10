# Copyright (c) 2026 Silicon Laboratories Inc.
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(silabs_ncp_wake)

if(CONFIG_SDIO_STACK)
  target_sources(app PRIVATE
    src/sdio.c
  )
  target_link_options(app PUBLIC
    -Wl,--wrap=sd_init
    -Wl,--wrap=sdio_init_func
    -Wl,--wrap=sdio_enable_func
    -Wl,--wrap=sdio_set_block_size
    -Wl,--wrap=sdio_read_byte
    -Wl,--wrap=sdio_write_byte
    -Wl,--wrap=sdio_write_blocks_fifo
  )
else()
  target_sources(app PRIVATE
    src/main.c
    src/peer.c
    src/pm_probe.c
  )
  target_link_options(app PUBLIC
    -Wl,--wrap=pm_device_runtime_get
    -Wl,--wrap=pm_device_runtime_put
    -Wl,--wrap=sli_cpc_timer_stop
  )
endif()
