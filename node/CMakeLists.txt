# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
# An OpenNR+ node on the ESP32-S3: OpenNR+'s sources as they are (ONRP_ROOT, from the Makefile), this radio below
# them. It sends.
cmake_minimum_required(VERSION 3.22)
if(NOT DEFINED ENV{ONRP_ROOT})
  message(FATAL_ERROR "build with `make node` in the folder above")
endif()
set(NOMODEM "${CMAKE_CURRENT_LIST_DIR}/../NoModem")
set(EXTRA_COMPONENT_DIRS "${NOMODEM}/components/esp_sdr" "${NOMODEM}/components/sdr_os")
set(SDKCONFIG_DEFAULTS "${NOMODEM}/components/lte_netif/sdkconfig.lte" "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(onrp_node)
