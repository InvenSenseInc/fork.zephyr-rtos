# Copyright (c) 2025 Croxel Inc.
# Copyright (c) 2025 CogniPilot Foundation
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_include_directories(.)
zephyr_library_include_directories(${ZEPHYR_HAL_TDK_MODULE_DIR}/icm506xx)

zephyr_library_sources(
  icm506xx.c
  icm506xx_bus.c
)

zephyr_library_sources_ifdef(CONFIG_TDK_APEX icm506xx_apex.c)
zephyr_library_sources_ifdef(CONFIG_SENSOR_ASYNC_API icm506xx_decoder.c)
zephyr_library_sources_ifdef(CONFIG_ICM506XX_STREAM icm506xx_stream.c)
zephyr_library_sources_ifdef(CONFIG_ICM506XX_TRIGGER icm506xx_trigger.c)
