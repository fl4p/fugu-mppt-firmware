cmake_minimum_required(VERSION 3.16)

# A fresh clone/worktree has empty submodule dirs; IDF then fails with a misleading "Failed to resolve component".
if (NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/components/Adafruit_BusIO/CMakeLists.txt"
        OR NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/components/SimpleCLI/SimpleCLI/src")
    message(FATAL_ERROR "Submodules are not checked out. Run: "
            "git -c protocol.file.allow=always submodule update --init --recursive --force")
endif ()

# Feature flags moved from WITH_* env vars to Kconfig (main/Kconfig.projbuild, CONFIG_FUGU_WITH_*).
# Reject stale env usage so an old `WITH_BLE=0 idf.py build` can't silently build the feature *on*.
foreach (_legacy WITH_BLE WITH_NETW WITH_SPROFILER WITH_VCONV WITH_MCPWM WITH_MEASURE_COIL WITH_WSYNC WITH_USB_MSC)
    if (DEFINED ENV{${_legacy}})
        message(FATAL_ERROR
                "${_legacy} env flag is gone — use CONFIG_FUGU_${_legacy} (idf.py menuconfig -> "
                "'Fugu MPPT firmware', or an sdkconfig fragment). See main/Kconfig.projbuild.")
    endif ()
endforeach ()

# These flags must act *before* project() runs Kconfig (sdkconfig fragment layering,
# EXCLUDE_COMPONENTS), so they can't read CONFIG_* directly. Resolve them by reading the same
# CONFIG_FUGU_* symbols out of the sdkconfig defaults chain (+ any live sdkconfig). main/CMakeLists
# reads CONFIG_FUGU_* normally for everything that happens after project().
if (NOT SDKCONFIG_DEFAULTS)
    if (DEFINED ENV{SDKCONFIG_DEFAULTS})
        set(SDKCONFIG_DEFAULTS $ENV{SDKCONFIG_DEFAULTS})
    else ()
        set(SDKCONFIG_DEFAULTS "sdkconfig.defaults")
    endif ()
endif ()

# Resolve a CONFIG_FUGU_* bool from the defaults chain then the live sdkconfig (later wins),
# falling back to `fallback` when set nowhere (mirrors the Kconfig default).
function(fugu_kconfig_bool out sym fallback)
    set(_v ${fallback})
    set(_live "${SDKCONFIG}") # -DSDKCONFIG=<path> isolates a variant; default is the project's sdkconfig
    if (NOT _live)
        set(_live sdkconfig)
    endif ()
    foreach (_f ${SDKCONFIG_DEFAULTS} ${_live})
        get_filename_component(_p "${_f}" ABSOLUTE BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
        if (EXISTS "${_p}")
            file(STRINGS "${_p}" _on REGEX "^${sym}=y")
            file(STRINGS "${_p}" _off REGEX "^(${sym}=n|# ${sym} is not set)")
            if (_on)
                set(_v 1)
            elseif (_off)
                set(_v 0)
            endif ()
        endif ()
    endforeach ()
    set(${out} ${_v} PARENT_SCOPE)
endfunction()

# Layer optional sdkconfig fragments / drop components so flag-gated features (and their flash cost)
# are only baked into builds that ask for them. Order matters — later fragments win.
fugu_kconfig_bool(_fugu_ble CONFIG_FUGU_WITH_BLE 1)
if (_fugu_ble)
    # NimBLE host selection + radio/thermal tunings Kconfig can't default from a projbuild.
    list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.d/ble")
    fugu_kconfig_bool(_fugu_bms_adv CONFIG_FUGU_WITH_BMS_ADV 0)
    if (_fugu_bms_adv)
        list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.d/bms_adv")
    endif ()
    fugu_kconfig_bool(_fugu_ble_bms CONFIG_FUGU_WITH_BLE_BMS 0)
    if (_fugu_ble_bms)
        list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.d/ble_bms")
    endif ()
endif ()
fugu_kconfig_bool(_fugu_netw CONFIG_FUGU_WITH_NETW 1)
fugu_kconfig_bool(_fugu_tlscon CONFIG_FUGU_WITH_TLS_CONSOLE 0)
if (_fugu_netw AND _fugu_tlscon)
    list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.d/tls_console")
endif ()
fugu_kconfig_bool(_fugu_https CONFIG_FUGU_WITH_HTTPS 0)
if (_fugu_netw AND _fugu_https)
    list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.d/tls")
endif ()
fugu_kconfig_bool(_fugu_portal CONFIG_FUGU_WITH_PORTAL 0)
if (_fugu_netw AND _fugu_portal)
    list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.d/portal")
endif ()
fugu_kconfig_bool(_fugu_usb_msc CONFIG_FUGU_WITH_USB_MSC 0)
if (_fugu_usb_msc)
    list(APPEND SDKCONFIG_DEFAULTS "sdkconfig.d/usb_msc")
endif ()
fugu_kconfig_bool(_fugu_sprof CONFIG_FUGU_WITH_SPROFILER 0)
if (NOT _fugu_sprof)
    # main.cpp guards its use; dropping the component removes its flash + ~8 KB .bss entirely.
    set(EXCLUDE_COMPONENTS esp32-semihosting-profiler)
endif ()

# arduino-esp32 declares a lot of optional managed deps (RainMaker / Insights / Modem / ESP-SR /
# Zigbee / Modbus / etc.) that we never use. With ARDUINO_SELECTIVE_COMPILATION (sdkconfig.defaults)
# we already drop the corresponding arduino library .cpp's, so the only references left are inside
# the unused managed components themselves — exclude those archives so they don't compile or link.
# Kept: cbor (transitive header), mdns, network_provisioning (auto-selected by ESP_WIFI_ENABLED).
# Unused arduino-esp32 transitive deps (RainMaker / Insights / Modem / ESP-SR / Zigbee / Modbus
# / etc.) are stubbed out via override_path in main/idf_component.yml. EXCLUDE_COMPONENTS doesn't
# work for managed components, so the override-to-empty-stub is the next-best lever.

# The OTA-over-BLE receiver (fl4p/esp-ota-ble) is a git dependency in main/idf_component.yml. A local
# checkout overrides it: -DESP_OTA_BLE_DIR=... or the env var, else ../esp-ota-ble if present.
if (NOT ESP_OTA_BLE_DIR AND DEFINED ENV{ESP_OTA_BLE_DIR})
    set(ESP_OTA_BLE_DIR $ENV{ESP_OTA_BLE_DIR})
endif ()
if (ESP_OTA_BLE_DIR)
    if (NOT EXISTS "${ESP_OTA_BLE_DIR}/CMakeLists.txt")
        message(FATAL_ERROR "esp-ota-ble not found at ESP_OTA_BLE_DIR=${ESP_OTA_BLE_DIR}")
    endif ()
elseif (EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../esp-ota-ble/CMakeLists.txt")
    set(ESP_OTA_BLE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../esp-ota-ble")
endif ()
if (ESP_OTA_BLE_DIR)
    message(STATUS "esp-ota-ble: local ${ESP_OTA_BLE_DIR}")
    list(APPEND EXTRA_COMPONENT_DIRS "${ESP_OTA_BLE_DIR}")
else ()
    message(STATUS "esp-ota-ble: from main/idf_component.yml")
endif ()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# esp-bootguard (S3 only, optional dev tool): the bootloader parks the chip in download mode after 3 crash
# resets. Used from ESP_BOOTGUARD_DIR, else ../../esp/esp-bootguard of this tree or of the main checkout (so git
# worktrees elsewhere find it), else the stock bootloader is built and the app lacks the guard component.
# An app OTA leaves the old bootloader in place; `ota bootloader <url>` or a serial flash replaces it.
if (IDF_TARGET STREQUAL "esp32s3")
    if (NOT ESP_BOOTGUARD_DIR AND DEFINED ENV{ESP_BOOTGUARD_DIR})
        set(ESP_BOOTGUARD_DIR $ENV{ESP_BOOTGUARD_DIR})
    endif ()
    if (ESP_BOOTGUARD_DIR)
        if (NOT EXISTS "${ESP_BOOTGUARD_DIR}/bootloader_components")
            message(FATAL_ERROR "esp-bootguard not found at ESP_BOOTGUARD_DIR=${ESP_BOOTGUARD_DIR}")
        endif ()
    else ()
        set(_fugu_bg_roots "${CMAKE_CURRENT_SOURCE_DIR}")
        find_package(Git QUIET)
        if (GIT_FOUND)
            execute_process(COMMAND "${GIT_EXECUTABLE}" -C "${CMAKE_CURRENT_SOURCE_DIR}" rev-parse
                            --path-format=absolute --git-common-dir
                            OUTPUT_VARIABLE _fugu_gitdir OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET
                            RESULT_VARIABLE _fugu_rc)
            if (_fugu_rc EQUAL 0 AND _fugu_gitdir)
                get_filename_component(_fugu_main "${_fugu_gitdir}" DIRECTORY)
                list(APPEND _fugu_bg_roots "${_fugu_main}")
            endif ()
        endif ()
        foreach (_r IN LISTS _fugu_bg_roots)
            if (EXISTS "${_r}/../../esp/esp-bootguard/bootloader_components")
                get_filename_component(ESP_BOOTGUARD_DIR "${_r}/../../esp/esp-bootguard" ABSOLUTE)
                break ()
            endif ()
        endforeach ()
    endif ()
    if (ESP_BOOTGUARD_DIR)
        message(STATUS "esp-bootguard: ${ESP_BOOTGUARD_DIR}")
        list(APPEND EXTRA_COMPONENT_DIRS "${ESP_BOOTGUARD_DIR}/components")
        idf_build_set_property(BOOTLOADER_EXTRA_COMPONENT_DIRS "${ESP_BOOTGUARD_DIR}/bootloader_components" APPEND)
    else ()
        message(WARNING "esp-bootguard: not found (ESP_BOOTGUARD_DIR, ../../esp/esp-bootguard of this tree or of "
                "the main checkout): building the stock bootloader, and the app lacks the bootguard component. Never "
                "put this image on a board with a bootguard bootloader: every software restart counts as a crash there.")
    endif ()
endif ()

if (SDKCONFIG)
    get_filename_component(_fugu_sdkconfig "${SDKCONFIG}" ABSOLUTE BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
else ()
    set(_fugu_sdkconfig "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig")
endif ()
if (EXISTS "${_fugu_sdkconfig}")
    set(_fugu_sdkconfig_existed 1)
endif ()

# arduino_events: 1.2 KB used at most (12-14), default 4096
idf_build_set_property(COMPILE_DEFINITIONS "ARDUINO_NETWORK_EVENT_TASK_STACK_SIZE=3072" APPEND)

project(fugu-firmware)

# sdkconfig.defaults* only seed options the live sdkconfig doesn't set yet, so a changed default is silently
# ignored by an existing sdkconfig. Warn about such keys. Mismatches a fresh sdkconfig already has (select,
# invalid default) are recorded in <sdkconfig>.fugu-baseline and not reported.
function(fugu_sdkconfig_read file prefix)
    file(STRINGS "${file}" _lines REGEX "^(CONFIG_[A-Za-z0-9_]+=|# CONFIG_[A-Za-z0-9_]+ is not set)")
    foreach (_l IN LISTS _lines)
        if (_l MATCHES "^# (CONFIG_[A-Za-z0-9_]+) is not set")
            set(_k ${CMAKE_MATCH_1})
            set(_v n)
        elseif (_l MATCHES "^(CONFIG_[A-Za-z0-9_]+)=(.*)$")
            set(_k ${CMAKE_MATCH_1})
            string(REGEX REPLACE "^([^\"][^ \t]*)[ \t]+#.*$" "\\1" _v "${CMAKE_MATCH_2}")
        endif ()
        set(${prefix}${_k} "${_v}" PARENT_SCOPE)
        list(APPEND ${prefix}keys ${_k})
    endforeach ()
    set(${prefix}keys ${${prefix}keys} PARENT_SCOPE)
endfunction()
function(fugu_sdkconfig_drift_check)
    idf_build_get_property(_defaults SDKCONFIG_DEFAULTS)
    foreach (_f ${_defaults})
        fugu_sdkconfig_read("${_f}" _d_)
        if (EXISTS "${_f}.${IDF_TARGET}")
            fugu_sdkconfig_read("${_f}.${IDF_TARGET}" _d_)
        endif ()
    endforeach ()
    fugu_sdkconfig_read("${_fugu_sdkconfig}" _l_)
    list(REMOVE_DUPLICATES _d_keys)
    set(_bad)
    foreach (_k ${_d_keys})
        if (DEFINED _l_${_k} AND NOT "${_l_${_k}}" STREQUAL "${_d_${_k}}")
            list(APPEND _bad "${_k}=${_d_${_k}}")
        endif ()
    endforeach ()
    set(_base_file "${_fugu_sdkconfig}.fugu-baseline")
    if (NOT _fugu_sdkconfig_existed)
        file(WRITE "${_base_file}" "${_bad}")
        return()
    endif ()
    set(_base)
    if (EXISTS "${_base_file}")
        file(READ "${_base_file}" _base)
    endif ()
    set(_msg)
    foreach (_e ${_bad})
        if (NOT _e IN_LIST _base)
            string(REGEX MATCH "^[^=]+" _k "${_e}")
            string(APPEND _msg "\n  ${_k}: sdkconfig ${_l_${_k}}, defaults ${_d_${_k}}")
        endif ()
    endforeach ()
    if (_msg)
        message(WARNING "${_fugu_sdkconfig} contradicts the sdkconfig defaults (an existing sdkconfig wins):${_msg}\n"
                "Fix: delete it (menuconfig edits in it are lost; keep wanted ones in an SDKCONFIG_DEFAULTS fragment) "
                "and run idf.py reconfigure with the same -B/-DSDKCONFIG.")
    endif ()
endfunction()
fugu_sdkconfig_drift_check()

# arduino-esp32's CMakeLists.txt doesn't list esp_wifi / network_provisioning in REQUIRES even
# though its public WiFi.h → WiFiType.h transitively includes esp_wifi_types.h and (when
# CONFIG_NETWORK_PROV_NETWORK_TYPE_WIFI=y, auto-selected from ESP_WIFI_ENABLED) WiFiGeneric.h
# includes network_provisioning/manager.h. Normally this works only because some unrelated
# managed transitive dep happens to PUBLIC-require these; stubbing the optional deps (RainMaker
# etc.) breaks that chain and the IDF strict-include checker errors any TU that touches WiFi.h.
# Patch by appending the missing PUBLIC requires from here.
idf_component_get_property(_arduino_lib espressif__arduino-esp32 COMPONENT_LIB)
target_link_libraries(${_arduino_lib} PUBLIC
        idf::esp_wifi idf::esp_event idf::esp_netif
        idf::espressif__network_provisioning)

set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fexceptions") # keep toolchain flags (IDF 6: picolibc specs). -mfp16-format=ieee

if (IDF_TARGET STREQUAL "esp32")
    set(FUGU_LITTLEFS_SRC config/fugu1/fugu1_esp32)
else ()
    set(FUGU_LITTLEFS_SRC config/lab/dry_mock)
endif ()
littlefs_create_partition_image(littlefs ${FUGU_LITTLEFS_SRC}
        FLASH_IN_PROJECT
)


# Image size (doc/image-size-reduction.md): -Os on core-0-only components; RT-path components keep -O2
set(FUGU_OS_COMPONENTS bt lwip espressif__mdns joltwallet__littlefs wpa_supplicant espressif__mqtt http_parser
        esp_http_client esp-tls tcp_transport esp_https_ota ESPTelnet SimpleCLI nvs_flash esp_netif
        esp_wifi esp_event espcoredump esp-ota-ble tamp espressif__esp_delta_ota app_update esp_partition vfs esp_phy
        esp_coex espressif__network_provisioning protocomm protobuf-c espressif__led_strip esp_driver_rmt esp_hal_rmt
        console bootloader_support efuse esp_app_format Arduino-LiquidCrystal-I2C esp_security
        mqtt wifi_provisioning)
idf_build_get_property(_fugu_comps BUILD_COMPONENTS)
foreach (_c ${FUGU_OS_COMPONENTS})
    if (_c IN_LIST _fugu_comps)
        idf_component_get_property(_l ${_c} COMPONENT_LIB)
        get_target_property(_t ${_l} TYPE)
        if (NOT _t STREQUAL "INTERFACE_LIBRARY")
            target_compile_options(${_l} PRIVATE -Os)
        endif ()
    endif ()
endforeach ()
# More targets at -Os for size experiments, e.g. -DFUGU_OS_TARGETS="tfpsacrypto;mbedx509" (etc/size-variants.sh OS=)
foreach (_t ${FUGU_OS_TARGETS})
    if (NOT TARGET ${_t})
        message(FATAL_ERROR "FUGU_OS_TARGETS: no target '${_t}'")
    endif ()
    target_compile_options(${_t} PRIVATE -Os)
endforeach ()
# Compile out ESP_LOGI/D/V of every component but main (our console log) and espcoredump (dump-save lines
# parsed by etc/e2e-test/test_coredump.py); runtime `log <tag> info` can't raise them
foreach (_c ${_fugu_comps})
    if (NOT _c MATCHES "^(main|espcoredump)$")
        idf_component_get_property(_l ${_c} COMPONENT_LIB)
        get_target_property(_t ${_l} TYPE)
        if (NOT _t STREQUAL "INTERFACE_LIBRARY")
            target_compile_definitions(${_l} PRIVATE LOG_LOCAL_LEVEL=ESP_LOG_WARN)
        endif ()
    endif ()
endforeach ()
# arduino-esp32: -Os except the sources the RT loop calls into (I2C/Wire for INA226/ADS1x15, GPIO, micros/millis)
idf_component_get_property(_al espressif__arduino-esp32 COMPONENT_LIB)
idf_component_get_property(_ad espressif__arduino-esp32 COMPONENT_DIR)
target_compile_options(${_al} PRIVATE -Os)
set_source_files_properties(
        ${_ad}/cores/esp32/esp32-hal-i2c-ng.c ${_ad}/cores/esp32/esp32-hal-i2c.c ${_ad}/cores/esp32/esp32-hal-gpio.c
        ${_ad}/cores/esp32/esp32-hal-misc.c ${_ad}/cores/esp32/esp32-hal-periman.c ${_ad}/libraries/Wire/src/Wire.cpp
        TARGET_DIRECTORY ${_al} PROPERTIES COMPILE_OPTIONS "-O2")
# digitalWrite()'s RGB_BUILTIN branch drags in the Arduino RMT HAL (+ IDF RMT RX); the board has no RGB LED on a virtual pin
target_compile_definitions(${_al} PRIVATE ESP32_ARDUINO_NO_RGB_BUILTIN)
