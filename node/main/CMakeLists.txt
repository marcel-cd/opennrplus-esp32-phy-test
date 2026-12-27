# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
set(here "${CMAKE_CURRENT_LIST_DIR}")
set(rx "${here}/../../firmware")
set(onrp "$ENV{ONRP_ROOT}") # ESP-IDF reads this file twice, once without the project's variables
set(stack "${onrp}/firmware/stack")
foreach(part phy mac net cdd ota node)
  set(CMAKE_CURRENT_LIST_DIR "${stack}/src/${part}")
  include("${stack}/src/${part}/sources.cmake")
endforeach()
set(CMAKE_CURRENT_LIST_DIR "${stack}/src/node")
include("${stack}/src/node/sources_zephyr.cmake")
set(CMAKE_CURRENT_LIST_DIR "${onrp}/firmware/join/src")
include("${onrp}/firmware/join/src/sources.cmake")
set(CMAKE_CURRENT_LIST_DIR "${here}")
set(node_src ${ONRP_PHY_PORT_SOURCES} ${ONRP_MAC_PDU_SOURCES} ${ONRP_MAC_CORE_SOURCES} ${ONRP_MAC_SEC_SOURCES}
    ${ONRP_MAC_ZEPHYR_SOURCES} "${stack}/src/mac/config/cfg_pb.c" ${ONRP_DLC_CVG_SOURCES} ${ONRP_NET_SOURCES} ${ONRP_NET_MAC_SOURCES}
    ${ONRP_CDD_SOURCES} ${ONRP_OTA_FMT_SOURCES} ${ONRP_OTA_SOURCES} ${ONRP_NODE_SOURCES} ${ONRP_NODE_ZEPHYR_SOURCES}
    ${ONRP_NODE_JOIN_SOURCES} ${ONRP_NODE_DIAG_SOURCES} ${ONRP_JOIN_SOURCES} ${ONRP_JOIN_PSA_SOURCES})
set(protos mac-config_001 mesh-messages_001 diagnostics_001)
set(gen "${CMAKE_CURRENT_BINARY_DIR}/proto")
file(MAKE_DIRECTORY "${gen}")
foreach(p ${protos})
  list(APPEND gen_src "${gen}/${p}.pb.c")
endforeach()
set(nr nr_front nr_build nr_encode nr_up nr_stream nr_kernels_c nr_find nr_packet nr_code nr_turbo nr_turbo_c)
list(TRANSFORM nr PREPEND "${rx}/nr/")
list(TRANSFORM nr APPEND ".c")
set(own main.c phy.c radio.c radio_rx.c radio_build.c radio_answer.c radio_tx.c radio_rssi.c radio_heard.c levels.c ../zephyr/shim_kernel.c ../zephyr/shim_settings.c)
idf_component_register(SRCS ${own} "${rx}/main/stream.c" "${rx}/main/link.c" ${nr}
    "${rx}/nr/nr_turbo_s3.S" "${rx}/nr/nr_front_s3.S" "${rx}/nr/nr_symbol_s3.S" "${rx}/nr/nr_up_s3.S" ${node_src} ${gen_src}
  INCLUDE_DIRS "." "../zephyr" "${rx}/nr" "${rx}/main" "${stack}/include" "${onrp}/firmware/join/include" "${gen}"
  PRIV_INCLUDE_DIRS "${here}/../../NoModem/components/esp_sdr/src"
  LDFRAGMENTS linker.lf
  REQUIRES esp_sdr sdr_os PRIV_REQUIRES esp_timer esp_hal_uart esp_driver_uart soc nvs_flash mbedtls nanopb esp_hw_support esp_system)
target_compile_definitions(${COMPONENT_LIB} PRIVATE NR_SUBSLOTS_MAX=5U) # the network's packets have 4
target_compile_options(${COMPONENT_LIB} PRIVATE $<$<COMPILE_LANGUAGE:C>:-include> $<$<COMPILE_LANGUAGE:C>:${here}/../onrp_conf.h>)
set_source_files_properties(${node_src} PROPERTIES COMPILE_OPTIONS "-Wno-format")
set_source_files_properties(radio_rssi.c "${rx}/main/stream.c" ${nr} PROPERTIES COMPILE_OPTIONS "-O3;-ffast-math")
set_source_files_properties(${ONRP_NODE_DIAG_SOURCES} PROPERTIES COMPILE_DEFINITIONS "ONRP_NODE_BUILD=\"esp32s3\"")
find_program(NANOPB_GENERATOR nanopb_generator REQUIRED)
foreach(p ${protos})
  add_custom_command(OUTPUT "${gen}/${p}.pb.c" "${gen}/${p}.pb.h"
    COMMAND ${NANOPB_GENERATOR} --output-dir=${gen} --proto-path=${onrp}/proto ${p}.proto
    DEPENDS "${onrp}/proto/${p}.proto" "${onrp}/proto/${p}.options" VERBATIM)
endforeach()
