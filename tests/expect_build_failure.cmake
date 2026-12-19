# Builds one negative compile target and passes only when the build fails
# and its output matches NEEDLE, a regular expression.
#
#   cmake -DBUILD_DIR=<dir> -DTARGET=<target> -DCONFIG=<config> \
#         -DNEEDLE=<regex> -P expect_build_failure.cmake

foreach(required IN ITEMS BUILD_DIR TARGET NEEDLE)
    if(NOT DEFINED ${required})
        message(FATAL_ERROR "expect_build_failure.cmake needs -D${required}")
    endif()
endforeach()
set(config_args "")
if(CONFIG)
    set(config_args --config "${CONFIG}")
endif()
# The compiler runs in the C locale, so GCC quotes with ASCII ' and the
# needles do not depend on the locale of the shell that runs ctest. Under a
# UTF-8 locale GCC quotes with U+2018 and U+2019.
execute_process(
    COMMAND "${CMAKE_COMMAND}" -E env LC_ALL=C LANG=C
        "${CMAKE_COMMAND}" --build "${BUILD_DIR}" --target "${TARGET}" ${config_args}
    RESULT_VARIABLE result
    OUTPUT_VARIABLE output
    ERROR_VARIABLE output)
if(result EQUAL 0)
    message(FATAL_ERROR "${TARGET} compiled, it must not")
endif()
if(NOT output MATCHES "${NEEDLE}")
    message(FATAL_ERROR "${TARGET} failed, but its output does not match '${NEEDLE}'\n${output}")
endif()
message(STATUS "${TARGET} refused as expected, output matches '${NEEDLE}'")
