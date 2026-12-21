# CXX_STANDARD 23 needs CMake 3.20.
cmake_minimum_required(VERSION 3.20)

# Reproducible images. The compiler writes source paths into debug info. Map
# this checkout and its build directory to fixed names so no image or ELF
# holds a checkout path. Consumers that map paths themselves can turn this
# off. Our code never uses __FILE__.
option(EMBEDDED_SENSOR_CODECS_MAP_PATHS
       "Map this checkout's paths to fixed names in macros and debug info" ON)
# The checkout map is also public, because a consumer's debug info names the
# public header directory. It maps only this checkout. When the build
# directory sits inside the checkout, GCC applies the last matching map, so
# the build map comes last.
set(embedded_sensor_codecs_public_path_options "")
set(embedded_sensor_codecs_path_options "")
if(EMBEDDED_SENSOR_CODECS_MAP_PATHS)
    get_filename_component(esc_source_real "${CMAKE_CURRENT_LIST_DIR}" REALPATH)
    get_filename_component(esc_binary_real "${CMAKE_CURRENT_BINARY_DIR}" REALPATH)
    foreach(esc_dir IN ITEMS "${CMAKE_CURRENT_LIST_DIR}" "${esc_source_real}")
        list(APPEND embedded_sensor_codecs_public_path_options
             "-ffile-prefix-map=${esc_dir}=embedded-sensor-codecs")
    endforeach()
    foreach(esc_dir IN ITEMS "${CMAKE_CURRENT_BINARY_DIR}" "${esc_binary_real}")
        list(APPEND embedded_sensor_codecs_path_options
             "-ffile-prefix-map=${esc_dir}=embedded-sensor-codecs-build")
    endforeach()
    list(REMOVE_DUPLICATES embedded_sensor_codecs_public_path_options)
    list(REMOVE_DUPLICATES embedded_sensor_codecs_path_options)
endif()

set(embedded_sensor_codecs_sources "src/pms_frame.cpp")

# Settings both the host and the ESP-IDF library take.
function(embedded_sensor_codecs_common target)
    set_target_properties(${target} PROPERTIES
        CXX_STANDARD 23
        CXX_STANDARD_REQUIRED ON)
    target_compile_options(${target}
        PUBLIC ${embedded_sensor_codecs_public_path_options}
        PRIVATE -ffunction-sections -fdata-sections ${embedded_sensor_codecs_path_options})
endfunction()

if(ESP_PLATFORM)
    idf_component_register(
        SRCS ${embedded_sensor_codecs_sources}
        INCLUDE_DIRS "include"
    )
    embedded_sensor_codecs_common(${COMPONENT_LIB})
    # ESP-IDF adds its own -std=gnu++26 (v6.1) as a build wide compile option,
    # which lands after the flag that CXX_STANDARD writes. This option comes
    # last, so an SDK default change cannot move the dialect of this
    # component's own source. CI checks the last -std flag.
    target_compile_options(${COMPONENT_LIB} PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:-std=gnu++23>")
else()
    project(embedded_sensor_codecs VERSION 1.2.0 LANGUAGES CXX)
    # Strict -std=c++23 on the host, the dialect the OpenSensor firmware host
    # tests use. The ESP-IDF build above uses gnu++23 like the firmware.
    if(NOT DEFINED CMAKE_CXX_EXTENSIONS)
        set(CMAKE_CXX_EXTENSIONS OFF)
    endif()

    # One release number in four places. The version.h macros, this project()
    # call, version in idf_component.yml and the newest heading in
    # CHANGELOG.md must agree, or configuring fails.
    set(esc_header "${CMAKE_CURRENT_LIST_DIR}/include/embedded_sensor_codecs/version.h")
    foreach(part IN ITEMS MAJOR MINOR PATCH)
        file(STRINGS "${esc_header}" esc_line
             REGEX "^#define EMBEDDED_SENSOR_CODECS_VERSION_${part} [0-9]+$")
        if(NOT esc_line MATCHES " ([0-9]+)$")
            message(FATAL_ERROR "version.h has no EMBEDDED_SENSOR_CODECS_VERSION_${part}")
        endif()
        set(esc_header_${part} ${CMAKE_MATCH_1})
    endforeach()
    set(esc_header_version
        "${esc_header_MAJOR}.${esc_header_MINOR}.${esc_header_PATCH}")
    file(STRINGS "${esc_header}" esc_line
         REGEX "^#define EMBEDDED_SENSOR_CODECS_VERSION_STRING \"[^\"]*\"$")
    string(REGEX REPLACE "^.*\"([^\"]*)\"$" "\\1" esc_header_string "${esc_line}")
    file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/idf_component.yml" esc_line
         REGEX "^version: \"[^\"]*\"$")
    string(REGEX REPLACE "^version: \"([^\"]*)\"$" "\\1" esc_manifest_version "${esc_line}")
    file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/CHANGELOG.md" esc_line
         REGEX "^## \\[[^]]*\\]" LIMIT_COUNT 1)
    string(REGEX REPLACE "^## \\[([^]]*)\\].*$" "\\1" esc_changelog_version "${esc_line}")
    foreach(esc_other IN ITEMS PROJECT_VERSION esc_header_string
            esc_manifest_version esc_changelog_version)
        if(NOT "${${esc_other}}" STREQUAL "${esc_header_version}")
            message(FATAL_ERROR "Version mismatch. version.h says "
                "${esc_header_version}, ${esc_other} says '${${esc_other}}'")
        endif()
    endforeach()

    # A top level host build writes compile_commands.json for clangd (.clangd).
    if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
        set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
    endif()

    option(ENABLE_SANITIZERS "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
    option(ENABLE_LIBRARY_ASSERTIONS "Build with the standard library's own precondition checks" OFF)

    add_library(embedded_sensor_codecs STATIC ${embedded_sensor_codecs_sources})
    add_library(walkthru_earth::embedded_sensor_codecs ALIAS embedded_sensor_codecs)
    target_include_directories(embedded_sensor_codecs PUBLIC
        "${CMAKE_CURRENT_LIST_DIR}/include")
    # The public headers need std::expected, so consumers need C++23 too.
    target_compile_features(embedded_sensor_codecs PUBLIC cxx_std_23)
    # Prove the library builds the way it runs on device.
    target_compile_options(embedded_sensor_codecs PRIVATE
        -fno-exceptions -fno-rtti -Wall -Wextra -Wpedantic)
    if(ENABLE_SANITIZERS)
        target_compile_options(embedded_sensor_codecs PUBLIC
            -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
        target_link_options(embedded_sensor_codecs PUBLIC
            -fsanitize=address,undefined -fno-sanitize-recover=all)
    endif()
    # The sanitizers do not see .error() read on a std::expected that holds a
    # value. These do, and abort. Each standard library ignores the other's
    # macro. The libc++ one needs libc++ 18 or later and does nothing before.
    if(ENABLE_LIBRARY_ASSERTIONS)
        target_compile_definitions(embedded_sensor_codecs PUBLIC
            _GLIBCXX_ASSERTIONS
            _LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_EXTENSIVE)
    endif()
    embedded_sensor_codecs_common(embedded_sensor_codecs)
endif()

if(NOT ESP_PLATFORM AND CMAKE_PROJECT_NAME STREQUAL PROJECT_NAME)
    include(CTest)
    if(BUILD_TESTING)
        target_compile_options(embedded_sensor_codecs PRIVATE -Werror)
        set(esc_warnings -Wall -Wextra -Wpedantic -Werror)

        function(embedded_sensor_codecs_test name)
            add_executable(${name} "tests/${name}.cpp")
            target_link_libraries(${name} PRIVATE embedded_sensor_codecs)
            target_include_directories(${name} PRIVATE "${CMAKE_CURRENT_LIST_DIR}/tests")
            set_target_properties(${name} PROPERTIES
                CXX_STANDARD 23
                CXX_STANDARD_REQUIRED ON)
            target_compile_options(${name} PRIVATE ${esc_warnings})
            add_test(NAME ${name} COMMAND ${name})
        endfunction()
        foreach(esc_test IN ITEMS test_pms_frame test_pms_answer test_pms_status
                test_sen6x test_sen6x_family test_sps30 test_sen5x
                test_sensirion_0x69
                test_ltr553 test_max17048 test_sgp4x test_sfa30 test_ens160
                test_scd4x test_scd30 test_senseair_s8 test_mhz19 test_module
                test_sht4x test_sht3x test_sht2x test_hdc1080 test_aht2x
                test_climate_identify test_bme280 test_bme68x test_bmp3xx
                test_bmp5xx test_bosch_identify test_i2c_scan test_headers
                test_check)
            embedded_sensor_codecs_test(${esc_test})
        endforeach()
        # The headers must hold up without exceptions and RTTI, as on device.
        target_compile_options(test_headers PRIVATE -fno-exceptions -fno-rtti)

        # Negative compiles. Each source must fail to build, and the build
        # output must name the reason, so a broken header cannot pass for an
        # intended refusal. The targets are not part of the normal build.
        function(embedded_sensor_codecs_refused name needle)
            add_library(${name} OBJECT EXCLUDE_FROM_ALL "tests/negative/${name}.cpp")
            target_link_libraries(${name} PRIVATE embedded_sensor_codecs)
            set_target_properties(${name} PROPERTIES
                CXX_STANDARD 23
                CXX_STANDARD_REQUIRED ON)
            target_compile_options(${name} PRIVATE ${esc_warnings})
            add_test(NAME refuses_${name}
                COMMAND ${CMAKE_COMMAND}
                    -DBUILD_DIR=${CMAKE_BINARY_DIR}
                    -DTARGET=${name}
                    -DCONFIG=$<CONFIG>
                    "-DNEEDLE=${needle}"
                    -P "${CMAKE_CURRENT_LIST_DIR}/tests/expect_build_failure.cmake")
            # Builds in one tree must not run at the same time.
            set_tests_properties(refuses_${name} PROPERTIES RESOURCE_LOCK build_tree)
        endfunction()
        embedded_sensor_codecs_refused(missing_column
            "module_column_missing_from_board_fields")
        embedded_sensor_codecs_refused(missing_selected_column
            "module_column_missing_from_board_fields")
        embedded_sensor_codecs_refused(dropped_result "nodiscard")
        embedded_sensor_codecs_refused(dropped_pms_identity "nodiscard")
        embedded_sensor_codecs_refused(dropped_pms_answer_check "nodiscard")
        embedded_sensor_codecs_refused(short_crc_word "sen6x_crc8")
        embedded_sensor_codecs_refused(dropped_sen5x_identify "nodiscard")
        embedded_sensor_codecs_refused(dropped_sps30_identify "nodiscard")
        embedded_sensor_codecs_refused(dropped_0x69_identify "nodiscard")
        embedded_sensor_codecs_refused(sen5x_short_word
            "span<const unsigned char, 3>")
        embedded_sensor_codecs_refused(sen5x_long_text "decode_text")
        embedded_sensor_codecs_refused(sen5x_descriptor_wrong_bit
            "static assertion failed.*sen5x_descriptor_table_inconsistent")
        embedded_sensor_codecs_refused(sen5x_descriptor_repeated_variant
            "static assertion failed.*sen5x_descriptor_table_inconsistent")
        embedded_sensor_codecs_refused(sen5x_descriptor_members_mismatch
            "static assertion failed.*sen5x_descriptor_table_inconsistent")
        embedded_sensor_codecs_refused(sgp4x_dropped_result "nodiscard")
        embedded_sensor_codecs_refused(sfa30_dropped_result "nodiscard")
        embedded_sensor_codecs_refused(ens160_dropped_result "nodiscard")
        embedded_sensor_codecs_refused(ltr553_dropped_identity "nodiscard")
        embedded_sensor_codecs_refused(sgp4x_short_reply "decode_words")
        embedded_sensor_codecs_refused(ens160_short_values "decode_values")
        # GCC and clang both say "constraints not satisfied" for a failed
        # requires clause.
        embedded_sensor_codecs_refused(sfa30_uart_oversize
            "constraints not satisfied")
        # The 7 word reply against the 9 word SEN66 extent. Clang prints
        # "7>' to 'const array<[...], value_words(...) aka 9>", GCC prints
        # "7>' to 'const std::array<short unsigned int, 9>".
        # expect_build_failure.cmake runs the compiler in the C locale, so
        # GCC quotes with ASCII ' as clang does.
        embedded_sensor_codecs_refused(sen6x_wrong_value_words
            "7>' to 'const (std::)?array<[^>]*9>")
        # The guard name, then ' (clang) or ( (GCC), so the needle cannot
        # match the negative source's own file name.
        embedded_sensor_codecs_refused(sen6x_unknown_variant_words
            "sen6x_layout_word_count_out_of_range[(']")
        embedded_sensor_codecs_refused(sen6x_layout_word_count
            "sen6x_layout_word_count_out_of_range[(']")
        embedded_sensor_codecs_refused(sen6x_layout_common_words
            "sen6x_layout_common_words_out_of_order[(']")
        embedded_sensor_codecs_refused(sen6x_layout_sentinel
            "sen6x_layout_sentinel_mismatch[(']")
        embedded_sensor_codecs_refused(sen6x_layout_field_past_end
            "sen6x_layout_field_past_end[(']")
        embedded_sensor_codecs_refused(sen6x_layout_field_repeated
            "sen6x_layout_field_repeated[(']")
        embedded_sensor_codecs_refused(sen6x_layout_field_wrong_kind
            "sen6x_layout_field_wrong_kind[(']")
        embedded_sensor_codecs_refused(sen6x_layout_capability_mismatch
            "sen6x_layout_capability_mismatch[(']")
        embedded_sensor_codecs_refused(climate_crc_dynamic_extent
            "climate_crc8 needs a fixed extent span")
        embedded_sensor_codecs_refused(dropped_climate_identity "nodiscard")
        embedded_sensor_codecs_refused(sht4x_short_reply "decode_measurement")
        embedded_sensor_codecs_refused(sht3x_short_words "decode_words")
        embedded_sensor_codecs_refused(aht2x_reply_without_crc
            "decode_measurement_crc")
        embedded_sensor_codecs_refused(rename_unknown_column
            "module_rename_column_unknown")
        embedded_sensor_codecs_refused(rename_unselected_column
            "module_rename_column_not_selected")
        embedded_sensor_codecs_refused(rename_repeated_column
            "module_rename_column_repeated")
        # A fixed extent span refuses a buffer of the wrong size. GCC prints
        # "cannot convert 'const std::array<unsigned char, 25>' to
        # 'std::span<const unsigned char, 26>'". Clang prints "no viable
        # conversion from 'const std::array<std::uint8_t, 25>' (aka 'const
        # array<unsigned char, 25>') to 'std::span<const std::uint8_t, ...",
        # so [)]? takes the closing parenthesis of its aka.
        embedded_sensor_codecs_refused(bme280_short_calibration
            "array<unsigned char, 25>'[)]? to 'std::span<const")
        embedded_sensor_codecs_refused(bme68x_short_field
            "array<unsigned char, 16>'[)]? to 'std::span<const")
        embedded_sensor_codecs_refused(bmp3xx_short_trim
            "array<unsigned char, 20>'[)]? to 'std::span<const")
        embedded_sensor_codecs_refused(bmp5xx_short_data
            "array<unsigned char, 5>'[)]? to 'std::span<const")
        embedded_sensor_codecs_refused(bosch_dropped_identity "nodiscard")
        embedded_sensor_codecs_refused(scan_dropped_plan "nodiscard")
        embedded_sensor_codecs_refused(scan_dropped_report "nodiscard")
        embedded_sensor_codecs_refused(scan_rows_out_of_order
            "scan_table_rows_out_of_order[(']")
        embedded_sensor_codecs_refused(scan_row_outside_family
            "scan_table_row_outside_family[(']")
        embedded_sensor_codecs_refused(scan_family_address_missing
            "scan_table_family_address_missing[(']")
        embedded_sensor_codecs_refused(scan_group_hazards_differ
            "scan_table_group_hazards_differ[(']")
        embedded_sensor_codecs_refused(scan_probe_wrong
            "scan_table_probe_wrong[(']")
        embedded_sensor_codecs_refused(scan_row_without_helper
            "scan_table_probe_wrong[(']")
        embedded_sensor_codecs_refused(scan_group_wrong
            "scan_table_group_wrong[(']")
        embedded_sensor_codecs_refused(scan_group_address_wrong
            "scan_table_group_wrong[(']")
        # GCC and clang both print the static_assert message after
        # "static assertion failed" on one line.
        embedded_sensor_codecs_refused(overlapping_slots
            "static assertion failed.*two modules write one board column")
        embedded_sensor_codecs_refused(malformed_pms_layout
            "static assertion failed.*pms_layout_table_inconsistent")
        embedded_sensor_codecs_refused(s8_input_read_count
            "static assertion failed.*senseair_s8_read_count")
        embedded_sensor_codecs_refused(s8_holding_read_count
            "static assertion failed.*senseair_s8_read_count")
        embedded_sensor_codecs_refused(mhz19c_zero_command
            "static assertion failed.*mhz19_zero_command")
        embedded_sensor_codecs_refused(mhz19c_span_command
            "static assertion failed.*mhz19_span_command")
        embedded_sensor_codecs_refused(mhz19c_range_command
            "static assertion failed.*mhz19_range_command")
    endif()
endif()
