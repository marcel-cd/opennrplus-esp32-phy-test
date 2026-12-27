# SPDX-FileCopyrightText: Copyright 2026 Marcel Graber <marcel.graber@gmail.com>
# SPDX-License-Identifier: Apache-2.0
set(nr ../nr/nr_front.c ../nr/nr_build.c ../nr/nr_encode.c ../nr/nr_up.c ../nr/nr_stream.c ../nr/nr_kernels_c.c ../nr/nr_find.c ../nr/nr_packet.c ../nr/nr_code.c ../nr/nr_turbo.c ../nr/nr_turbo_c.c)
if(NRPLUS_SEND)
  set(send "send.c" "ping.c" "uplink.c")
endif()
idf_component_register(SRCS ${send} "main.c" "trigger.c" "link.c" "listen.c" "hear.c" "follow.c" "take.c" "stream.c" "check.c" "check_rx.c" "time_build.c" "answer.c" ${nr} ../nr/nr_turbo_s3.S ../nr/nr_front_s3.S ../nr/nr_symbol_s3.S ../nr/nr_up_s3.S
                       INCLUDE_DIRS "." "../nr"
                       PRIV_INCLUDE_DIRS "../../NoModem/components/esp_sdr/src"
                       REQUIRES esp_sdr sdr_os PRIV_REQUIRES esp_timer esp_hal_uart esp_driver_uart soc)
set_source_files_properties(trigger.c stream.c ${nr} PROPERTIES COMPILE_OPTIONS "-O3;-ffast-math")
# The network's packets have 4 subslots at most; the longest that fits beside the answer's samples (answer.c).
target_compile_definitions(${COMPONENT_LIB} PRIVATE NR_SUBSLOTS_MAX=5U)
if(NRPLUS_SEND)
  target_compile_definitions(${COMPONENT_LIB} PRIVATE NRPLUS_SEND=1)
endif()
