# Copyright (c) 2022, LexxPluss Inc.
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice,
#    this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright notice,
#    this list of conditions and the following disclaimer in the documentation
#    and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
# ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
# WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR
# ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
# (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
# ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
# SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

cmake_minimum_required(VERSION 3.13.1)

# The variant feature file is read before find_package(Zephyr): besides plain flags it adds
# devicetree overlays and Kconfig fragments (EXTRA_DTC_OVERLAY_FILE, EXTRA_CONF_FILE), which are
# fixed by find_package(Zephyr) and would be silently ignored if the file were read later.
if(FEATURES_FILE)
    include(${FEATURES_FILE})
endif()

# The LED strips are built in unless a features file turns them off.
if(NOT DEFINED ENABLE_LED_STRIP)
    set(ENABLE_LED_STRIP 1)
endif()

# PGV is part of every image unless the features file says the robot has none.
# This is the one option that defaults to on.
if(NOT DEFINED ENABLE_PGV)
    set(ENABLE_PGV 1)
endif()

# LCS and PGV cannot coexist: both need the same RS485 port and enable pins.
if(ENABLE_LCS AND ENABLE_PGV)
    message(FATAL_ERROR
        "ENABLE_LCS and ENABLE_PGV both claim uart4 and the pgv_en/pgv_en_n pins: set ENABLE_PGV to 0")
endif()

# PE6 is SPI4 MOSI for the front-left LED strip; a board that uses it as the PLC DE has no strip.
if(ENABLE_PLC_DE_ON_PE6 AND ENABLE_LED_STRIP)
    message(FATAL_ERROR
        "ENABLE_PLC_DE_ON_PE6 and ENABLE_LED_STRIP both claim PE6: set ENABLE_LED_STRIP to 0")
endif()
if(ENABLE_PLC_DE_ON_PE6)
    list(APPEND EXTRA_DTC_OVERLAY_FILE ${CMAKE_CURRENT_LIST_DIR}/overlays/plc_de_on_pe6.overlay)
endif()

# The DTCM reservation that turns the watchdog tombstone into reserved memory rather than memory
# nobody happens to use yet. Added here because Kconfig and the devicetree are fixed by
# find_package(Zephyr) below, and applied to EVERY image rather than named per target: a build that
# carries the record must not be configurable without it. See overlays/forensics_dtcm.overlay, and
# src/tof_watchdog_tombstone.cpp for the compile-time check that this line is what satisfies.
list(APPEND EXTRA_DTC_OVERLAY_FILE ${CMAKE_CURRENT_LIST_DIR}/overlays/forensics_dtcm.overlay)

# An L7 image verifies the stored blob on the main stack at boot, which does not fit the default
# main stack: see overlays/tof_l7.conf for the per-frame measurement. Kconfig is fixed by
# find_package(Zephyr) below, so the fragment is added here, and only for L7 builds -- every other
# image is configured exactly as before.
if(ENABLE_TOF_L7_ULD)
    list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/overlays/tof_l7.conf)
endif()

# THE HARDWARE WATCHDOG HAS EXACTLY ONE FEEDER, AND THIS IS WHAT KEEPS IT THAT WAY.
#
# The property is not checkable in the binary: wdt_feed() is a Zephyr syscall that, without
# userspace, inlines into an indirect call through the driver's API table, so there is no symbol to
# count call sites of. What IS checkable is the source, and this is where a second call site would
# be introduced -- most plausibly by somebody restoring the old one-second timer feed while chasing
# an unrelated reset, which is exactly the change that would silently undo all of this.
file(GLOB_RECURSE wdt_feed_sources ${CMAKE_CURRENT_LIST_DIR}/src/*.cpp ${CMAKE_CURRENT_LIST_DIR}/src/*.hpp)
set(wdt_feed_callers "")
foreach(f ${wdt_feed_sources})
    file(READ ${f} contents)
    # A real call, not the name in prose. Every actual call passes a device, so it opens with an
    # identifier or an address-of; the comments that discuss this rule write `wdt_feed()` with
    # nothing between the parentheses. That difference is what separates them.
    if(contents MATCHES "[^a-zA-Z_]wdt_feed[ \t]*\\([ \t]*[A-Za-z_&]")
        get_filename_component(base ${f} NAME)
        if(NOT base STREQUAL "tof_watchdog_feeder.cpp")
            list(APPEND wdt_feed_callers ${base})
        endif()
    endif()
endforeach()
if(wdt_feed_callers)
    message(FATAL_ERROR
        "wdt_feed() is called outside tof_watchdog_feeder.cpp: ${wdt_feed_callers}. "
        "The hardware watchdog has exactly one feeder, it is a thread, and it feeds only while the "
        "watched work keeps finishing. A second call site -- especially one reachable from an "
        "interrupt -- restores the failure this was built to end. See tof_watchdog_feeder.hpp.")
endif()

# The bench driver runs the whole ULD path on the shell thread, which the default shell stack does
# not cover: see overlays/tof_package_bench.conf for the measurement. Appended here rather than in
# the ENABLE_TOF_PACKAGE_BENCH block further down, because Kconfig is fixed by find_package(Zephyr)
# below and that block runs after it.
if(ENABLE_TOF_PACKAGE_BENCH)
    list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/overlays/tof_package_bench.conf)
endif()

# The unattended runtime keeps the revert armed unless told otherwise, and the deadman needs the
# image-manager query to ask whether this image is confirmed. Appended here for the same reason as
# the bench's: Kconfig is fixed by find_package(Zephyr) below.
if(ENABLE_TOF_PACKAGE_AUTO AND NOT DEFINED TOF_PACKAGE_AUTO_DEADMAN)
    set(TOF_PACKAGE_AUTO_DEADMAN ON)
endif()
if(ENABLE_TOF_PACKAGE_AUTO AND TOF_PACKAGE_AUTO_DEADMAN)
    list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/overlays/tof_package_auto_deadman.conf)
endif()

# Without LED strips the spi2/spi4/spi6 nodes and the strip drivers go too. Kconfig and the
# devicetree are fixed by find_package(Zephyr) below, so both fragments are added here.
if(NOT ENABLE_LED_STRIP)
    list(APPEND EXTRA_DTC_OVERLAY_FILE ${CMAKE_CURRENT_LIST_DIR}/overlays/no_led_strip.overlay)
    list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/overlays/no_led_strip.conf)
endif()

# The LCS host owns uart4 with DMA and the async UART API: see overlays/lcs_uart4_dma.overlay and
# overlays/lcs.conf. Kconfig and the devicetree are fixed by find_package(Zephyr) below, so both
# are added here, and only for LCS builds.
if(ENABLE_LCS)
    list(APPEND EXTRA_DTC_OVERLAY_FILE ${CMAKE_CURRENT_LIST_DIR}/overlays/lcs_uart4_dma.overlay)
    list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/overlays/lcs.conf)
endif()

find_package(Zephyr)
project(lexxpluss_apps)

FILE(GLOB app_sources src/*.cpp)
# No LED strips: the controller is not built (its call sites are under #ifdef ENABLE_LED_STRIP).
if(NOT ENABLE_LED_STRIP)
    list(FILTER app_sources EXCLUDE REGEX "/led_controller\\.cpp$")
endif()
FILE(GLOB ros_sources ../ros_msgs/*.cpp)
# The glob would otherwise compile it and register the pgv shell command.
if(NOT ENABLE_PGV)
    list(FILTER app_sources EXCLUDE REGEX "/pgv_controller\\.cpp$")
endif()
# The glob would otherwise compile it in every image, and it needs the async UART API of the LCS build.
if(NOT ENABLE_LCS)
    list(FILTER app_sources EXCLUDE REGEX "/lcs_controller\\.cpp$")
endif()
target_sources(app PRIVATE ${app_sources} ${ros_sources})

# LOAD-BEARING, NOT TIDY, AND -Werror=switch-enum ALONE DID NOT DO IT.
#
# tof_commission_map.cpp translates the firmware's internal enums into wire values. A switch that
# does not handle an enumerator is not an error in C++; it falls through, and the wire silently
# gains a meaning nobody wrote.
#
# The guard used to be -Werror=switch-enum on its own, with a comment claiming a new enumerator
# would fail the build. It does not. GCC reports a missing enumerator in a switch with no `default`
# under -Wswitch, and -Werror=switch-enum promotes only -Wswitch-enum -- so the diagnostic that
# actually fires stayed a warning. Three enumerators this baseline has were unmapped underneath it
# and fell through to internal_error: begin_refusal::nonce_exhausted, commit_refusal::wrong_issuer
# and proof refusal::challenge_foreign.
#
# Both are needed, and they catch different mistakes. -Werror=switch catches the missing enumerator.
# -Werror=switch-enum catches the next person silencing it with a `default:` label, which would make
# -Wswitch go quiet while the fall-through came back.
#
# IT HAS TO BE HERE AS WELL AS IN THE SUITES. A suite can only fail for a tree it compiles, and the
# obligation -- "a new enumerator must be mapped" -- belongs to the production image, where the
# mapper actually ships.
set_source_files_properties(${CMAKE_CURRENT_SOURCE_DIR}/src/tof_commission_map.cpp
    PROPERTIES COMPILE_OPTIONS "-Werror=switch;-Werror=switch-enum")
# docs/can holds the generated production half of the CAN wire contracts --
# identifiers, field encodings and the cliff status classification table. Production
# code includes it directly, exactly as the tests do, so there is no vendored copy to
# drift from the contract it was generated from. Only tof_cliff_contract.h is meant to
# be reachable this way; the vector header and the commissioning timing profile are
# separate artefacts and are not on this path by accident.
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../ros_msgs
                                       ${CMAKE_CURRENT_SOURCE_DIR}/../docs/can)

# ONE BOUNDED WAY TO TRANSMIT, enforced here because the unbounded way looks identical at the
# call site. can_send() with a null callback waits for acknowledgement with K_FOREVER whatever
# timeout is passed to it (see src/zcan_bounded_send.hpp), so a bus with no other node awake
# stops the calling thread for good. Every sender goes through zcan_bounded_send::send(); this
# refuses to configure if a null-callback call comes back, in a new module or a merge, rather
# than letting it ship and be found on a vehicle whose host was switched off.
file(GLOB_RECURSE _can_send_sources ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp
                                    ${CMAKE_CURRENT_SOURCE_DIR}/src/*.hpp)
set(_blocking_can_send "")
foreach(_f ${_can_send_sources})
    if(_f STREQUAL ${CMAKE_CURRENT_SOURCE_DIR}/src/zcan_bounded_send.cpp)
        continue()  # the one place allowed to call can_send at all
    endif()
    file(STRINGS ${_f} _hits REGEX "can_send[ \t]*\\(.*(nullptr|NULL)[ \t]*,[ \t]*(nullptr|NULL)")
    if(_hits)
        get_filename_component(_name ${_f} NAME)
        list(APPEND _blocking_can_send ${_name})
    endif()
endforeach()
if(_blocking_can_send)
    message(FATAL_ERROR
        "can_send() with a null callback waits for acknowledgement forever, whatever timeout "
        "it is given: a bus with no other node awake stops the caller permanently. Use "
        "zcan_bounded_send::send() instead. Found in: ${_blocking_can_send}")
endif()

if(ENABLE_LED_STRIP)
    add_definitions(-DENABLE_LED_STRIP)
endif()
if(DEFINED AUTO_CHARGE_DOCKED_TIMEOUT_MS)
    add_definitions(-DAUTO_CHARGE_DOCKED_TIMEOUT_MS=${AUTO_CHARGE_DOCKED_TIMEOUT_MS})
endif()

if(ENABLE_INTERLOCK)
    add_definitions(-DENABLE_INTERLOCK)
endif()

if(USE_TWO_STATE_KEY_SWITCH)
    add_definitions(-DUSE_TWO_STATE_KEY_SWITCH)
endif()

# Diagnostic-only: bypass safety-lidar assertion for stationary AUTO_CHARGE testing.
# Must NEVER be enabled on a robot that is allowed to drive.
if(BYPASS_SAFETY_LIDAR_FOR_AUTOCHARGE_TEST)
    add_definitions(-DBYPASS_SAFETY_LIDAR_FOR_AUTOCHARGE_TEST)
    message(WARNING "UNSAFE BUILD: BYPASS_SAFETY_LIDAR_FOR_AUTOCHARGE_TEST is enabled. "
                    "Safety lidar assertion is forced to false. "
                    "DO NOT flash to a robot allowed to drive.")
endif()

if(ENABLE_PUSH_MODE)
    add_definitions(-DENABLE_PUSH_MODE)
endif()

if(ENABLE_PGV)
    add_definitions(-DENABLE_PGV)
endif()

# The LCS host owns uart4 with DMA and the async UART API.
if(ENABLE_LCS)
    add_definitions(-DENABLE_LCS)
endif()

# The shell command `lcs stat` prints the counter names too (about 440 B of flash). Off unless the features file asks.
if(ENABLE_LCS_DIAG_NAMES)
    add_definitions(-DENABLE_LCS_DIAG_NAMES)
endif()

# ToF chain enumeration glue (AMRSW-2322 Phase 2). Owns i2c2: the tug
# encoder polling thread is not started and resolves to "disconnected".
# Mutually exclusive with the diagnostic build (enforced by #error).
if(ENABLE_TOF_CHAIN)
    add_definitions(-DENABLE_TOF_CHAIN)
    message(WARNING "TOF CHAIN BUILD: tug encoder polling is disabled; "
                    "the ToF chain owns i2c2. Driver return-code hardware "
                    "verification is still pending.")
endif()

# The automatic-commissioning build: the cliff image plus the hardware entropy the session token
# needs. A separate flag, a separate overlay and a separate Kconfig fragment, so that every other
# image -- product, chain, cliff -- comes out byte for byte as it did before this existed.
#
# WHAT THIS FLAG DOES AND DOES NOT DO. It compiles the downlink runtime, the bus binding and the
# entropy module, and tof_chain_controller::init() now starts them through tof_commission_wiring: the
# receive filter goes in, a session token is drawn and announced, and every request is answered.
#
# WHAT IT STILL DOES NOT DO is commission anything. The two deployment decisions that govern that --
# entertain a request at all, and re-enumerate the chain when one arrives -- are the devicetree
# properties commission-profile-enabled and commission-enumeration-permitted, absent by default and
# absent from the auto-commission overlay. An image acquires neither by linking the code that could
# perform them.
if(ENABLE_TOF_AUTO_COMMISSION)
    if(NOT ENABLE_TOF_CLIFF_ULD)
        message(FATAL_ERROR "ENABLE_TOF_AUTO_COMMISSION requires ENABLE_TOF_CLIFF_ULD")
    endif()
    add_definitions(-DENABLE_TOF_AUTO_COMMISSION)
endif()

# Cliff ToF: the vendored VL53L4CX ULD and its Zephyr platform layer. Off by
# default. With it on, the whole cliff data path is reachable from
# tof_chain_controller, so this option now costs what the feature costs; there is
# no longer a staged series to measure it in pieces. See the retirement note in
# the commit that removed TOF_CLIFF_BUDGET.
if(ENABLE_TOF_CLIFF_ULD)
    # The chain flag is a DEPENDENCY, not a neighbour. i2c2 is the tug encoder's
    # bus until ENABLE_TOF_CHAIN replaces its init with init_disconnected_for_tof()
    # and starts no polling thread for it (see main.cpp). The cliff ULD reaches the
    # same bus, so the combination without the chain flag gives one bus two owners,
    # no chain overlay and no ownership handover. Refuse it at configure time rather
    # than let it link.
    #
    # This used to add "and TOF_CLIFF_BUDGET >= 5 does so from a SYS_INIT at boot,
    # before anyone could intervene". That is no longer true and the sentence is
    # removed rather than left to mislead: the budget probes now register an anchor
    # that keeps the walk linked without executing it during init, because they
    # measure REACHABLE code and a boot-time run only ever probed an unpowered,
    # uncommissioned bus. The dependency below stands on its own without it.
    if(NOT ENABLE_TOF_CHAIN)
        message(FATAL_ERROR
            "ENABLE_TOF_CLIFF_ULD requires ENABLE_TOF_CHAIN: without it the tug "
            "encoder keeps i2c2 and its polling thread, while the cliff ULD "
            "drives the same bus.")
    endif()
    include(${CMAKE_CURRENT_SOURCE_DIR}/third_party/st/vl53l4cx_uld/vl53l4cx_sources.cmake)
    target_sources(app PRIVATE ${VL53L4CX_ULD_PRODUCTION_SOURCES})
    target_include_directories(app PRIVATE ${VL53L4CX_ULD_INCLUDE_DIRS})
    # Third-party code, exempted narrowly rather than by deleting files or by a
    # global -Wno-*. Only this target's compile options are affected.
    set_source_files_properties(${VL53L4CX_ULD_PRODUCTION_SOURCES} PROPERTIES
        COMPILE_OPTIONS "-Wno-unused-parameter;-Wno-sign-compare;-Wno-unused-but-set-variable;-Wno-missing-field-initializers")
    # The sensor layer itself. Compiled whenever the ULD is.
    target_sources(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src/tof_cliff_sensor.c)
    # src/*.cpp is globbed at the top of this file, so tof_acquisition.cpp is already a
    # source of every build. It needs this definition to compile its body: without the
    # ULD's include directories a chain build without the cliff sensors failed on
    # vl53l4cx.h, which is exactly what its guard prevents.
    add_definitions(-DENABLE_TOF_CLIFF_ULD)
endif()

# Hanging-object ToF: the vendored VL53L7CX ULD, our Zephyr platform layer, and the blob machinery
# that lets the 86,016-byte device firmware live in storage_partition instead of in the signed
# image. Off by default, and nothing in this branch turns it on. The acquisition layer now has a
# grid lifecycle -- open, configure, start, read, stop, dispatched per model -- but no production
# descriptor binds it: build_descriptors() still hands every grid position the named -ENOSYS stub
# in tof_acquisition.cpp. So with the flag off the image is unchanged and with it on the driver is
# present and unreachable.
#
# The explicit source list compiles the ULD core and our platform only. The plugins and the STM32
# BSP wrapper stay vendored and do not enter any image; see third_party/st/vl53l7cx_uld/UPSTREAM.md.
if(ENABLE_TOF_L7_ULD)
    # L7 receives its bus from a per-device context, so this flag needs no chain.
    # open() and every transfer refuse an absent/unbound context. Callers must
    # avoid controllers already owned by another device. The L4 chain guard stays:
    # its port still resolves i2c2 directly.

    # THE FILESYSTEM IS NOT REMOVED HERE, and the reason is a measurement rather than inheritance.
    #
    # The development images that carried this driver also dropped the FAT stack, on the grounds
    # that an L7 image does not fit beside it. Re-measured after this branch merged prod at
    # 0084f750, against the clean Zephyr tree, chain + cliff with the filesystem still configured,
    # VERSION=9.9.9-cmp, against the 261,712 B ceiling for zephyr.signed.bin:
    #
    #   flag off   245,608 B signed, 16,104 B spare
    #   flag on    247,560 B signed, 14,152 B spare   (+1,952 B)
    #
    # ONE TREE WITH AND WITHOUT THE FLAG is the only thing those two lines compare. What this
    # branch adds is a different number: in the flag-on configuration this tree is +1,880 B signed
    # against prod at 0084f750, and that belongs to the grid lifecycle and the grid publisher
    # rather than to the driver. Both figures move with the base, so re-measure them rather than
    # carry them forward.
    #
    # READ THE +1,952 B CAREFULLY RATHER THAN AS A PASS. It is not the driver's cost. No
    # production table binds the L7 adapter: build_descriptors() still gives every grid position
    # the named -ENOSYS stub and leaves grid_ops null, so the grid lifecycle is reachable only
    # through a function-pointer table nothing fills, and --gc-sections keeps the dispatch while
    # dropping most of what it would have called. The two ULD objects this list compiles carry
    # 5,932 B of text and 2,673 B of rodata before the link -- a reference for what binding them
    # will move, not a prediction, since inlining and --gc-sections change it again once there are
    # callers.
    #
    # The grid publisher and packer are NOT in this list, and nothing of them survives the link
    # today: the flag-on image carries no tof_grid_pub or grid packer symbol, and they are built
    # and exercised by lexxpluss_apps/tests/tof_cliff_sensor only. Their in-image cost, and the
    # cost of an adapter that is actually bound, are both unmeasured and belong to the wiring
    # change that creates the callers. The runtime monitoring and the boot recovery are likewise
    # not measured here. So nothing here supports an estimate of the headroom that will be left
    # after wiring, and none is offered -- and none of it is an account of why the development
    # images overflowed, which was never measured contribution by contribution.
    #
    # It is not forced by THIS change, and removing ~26 KB of product content is not something a
    # driver's build block should do on the way past. It is a change about what the image CONTAINS,
    # it needs its own justification and its own verification, and whoever makes it must re-measure
    # on the configuration they are actually shipping rather than quote this comment.

    include(${CMAKE_CURRENT_SOURCE_DIR}/third_party/st/vl53l7cx_uld/vl53l7cx_sources.cmake)
    target_sources(app PRIVATE ${VL53L7CX_ULD_PRODUCTION_SOURCES})
    # The generated expectation header names tof_l7_blob::expectation, a type owned by src/.
    # Quoted includes otherwise search from the vendor directory and cannot find it.
    target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
                                           ${VL53L7CX_ULD_INCLUDE_DIRS})
    # Third-party code, exempted narrowly rather than by deleting files or by a global -Wno-*.
    set_source_files_properties(${VL53L7CX_PATCHED_DIR}/vl53l7cx_api.c PROPERTIES
        COMPILE_OPTIONS "-Wno-unused-parameter;-Wno-sign-compare;-Wno-unused-but-set-variable")
    add_definitions(-DENABLE_TOF_L7_ULD)
endif()

# Package bench: registers shell commands only, with no automatic acquisition.
# Requires the L7 driver and a provisioned blob; no product target enables it.
if(ENABLE_TOF_PACKAGE_BENCH)
    if(NOT ENABLE_TOF_L7_ULD)
        message(FATAL_ERROR
            "ENABLE_TOF_PACKAGE_BENCH requires ENABLE_TOF_L7_ULD: the bench driver exists to call "
            "the L7 lifecycle, and without the driver there is nothing to call.")
    endif()
    if(ENABLE_TOF_PACKAGE_AUTO)
        message(FATAL_ERROR
            "ENABLE_TOF_PACKAGE_BENCH and ENABLE_TOF_PACKAGE_AUTO claim the same device: the shell "
            "commands and the runtime thread would drive one sensor through one set of unlocked "
            "objects. Pick one.")
    endif()
    add_definitions(-DENABLE_TOF_PACKAGE_BENCH)
endif()

# Auto runtime uses registered IDs unless bench overrides them. Rate has no
# accepted default.
if(ENABLE_TOF_PACKAGE_AUTO)
    if(NOT ENABLE_TOF_L7_ULD)
        message(FATAL_ERROR
            "ENABLE_TOF_PACKAGE_AUTO requires ENABLE_TOF_L7_ULD: the runtime exists to drive the "
            "L7 lifecycle, and without the driver there is nothing to drive.")
    endif()
    if(NOT DEFINED TOF_PACKAGE_AUTO_HZ)
        message(FATAL_ERROR
            "ENABLE_TOF_PACKAGE_AUTO needs TOF_PACKAGE_AUTO_HZ: no sustainable rate has been "
            "accepted for this geometry, so there is no default to fall back to.")
    endif()
    # Pass only defined overrides; an empty -D would shadow the registry.
    foreach(override TOF_PACKAGE_AUTO_DATA_ID TOF_PACKAGE_AUTO_HEALTH_ID)
        if(DEFINED ${override})
            add_definitions(-D${override}=${${override}})
            message(WARNING
                "package_tof runtime: ${override}=${${override}} overrides the allocation in "
                "src/tof_can_ids.hpp. Bench use only.")
        endif()
    endforeach()
    # Startup budgets are policy defaults, unlike CAN IDs and rate.
    if(NOT DEFINED TOF_PACKAGE_AUTO_CLAIMS)
        set(TOF_PACKAGE_AUTO_CLAIMS 6)
    endif()
    if(NOT DEFINED TOF_PACKAGE_AUTO_TAKEOVERS)
        set(TOF_PACKAGE_AUTO_TAKEOVERS 1)
    endif()
    if(NOT DEFINED TOF_PACKAGE_AUTO_QUIESCE_FIRST)
        set(TOF_PACKAGE_AUTO_QUIESCE_FIRST 1)
    endif()
    # Default ON: rollback needs a reset, and a wedged Package thread may leave
    # the board watchdog fed. Auto has no pkg_tof hold command.
    if(TOF_PACKAGE_AUTO_DEADMAN)
        add_definitions(-DENABLE_TOF_PACKAGE_AUTO_DEADMAN)
        message(STATUS "package_tof runtime: unattended revert ARMED (one window per flash)")
    else()
        message(WARNING
            "package_tof runtime: unattended revert DISABLED. Nothing in this image will reset "
            "the board if the Package thread wedges, so its unconfirmed trailer protects it only "
            "against a reset that comes from somewhere else.")
    endif()
    add_definitions(-DENABLE_TOF_PACKAGE_AUTO
                    -DTOF_PACKAGE_AUTO_HZ=${TOF_PACKAGE_AUTO_HZ}
                    -DTOF_PACKAGE_AUTO_CLAIMS=${TOF_PACKAGE_AUTO_CLAIMS}
                    -DTOF_PACKAGE_AUTO_TAKEOVERS=${TOF_PACKAGE_AUTO_TAKEOVERS}
                    -DTOF_PACKAGE_AUTO_QUIESCE_FIRST=${TOF_PACKAGE_AUTO_QUIESCE_FIRST})
endif()

if(VERSION)
    add_definitions(-DVERSION=${VERSION})
endif()
