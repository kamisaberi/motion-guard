# File: /home/kami/motion-guard/CMakeLists.txt

cmake_minimum_required(VERSION 3.20)
project(motion_guard VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(CMAKE_SKIP_BUILD_RPATH FALSE)
set(CMAKE_BUILD_WITH_INSTALL_RPATH FALSE)
set(CMAKE_INSTALL_RPATH "/usr/local/lib")
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(
        -O3
        -march=native
        -Wall
        -Wextra
        -Werror=return-type
        -fno-omit-frame-pointer
    )
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../blackbox-sentinel/include
    /usr/local/include
)

find_package(Threads REQUIRED)
find_package(SentinelCenturyPillars QUIET PATHS /usr/local/lib/cmake/SentinelCenturyPillars)
find_library(BLACKBOX_LIB blackbox REQUIRED PATHS /usr/local/lib /usr/lib)
find_library(XINFER_LIB xinfer REQUIRED PATHS /usr/local/lib /usr/lib)
find_library(SENTINELFS_LIB sentinelfs REQUIRED PATHS /usr/local/lib /usr/lib)

message(STATUS "[motion-guard] Linked Blackbox Essential: ${BLACKBOX_LIB}")
message(STATUS "[motion-guard] Linked Xinfer Essential:   ${XINFER_LIB}")
message(STATUS "[motion-guard] Century Pillars SDK Found: ${SentinelCenturyPillars_FOUND}")

set(LIB_SOURCES
    src/core/tsc_clock.cpp
    src/protocols/ethercat_l2.cpp
    src/protocols/canfd_bus.cpp
    src/protocols/shm_motion.cpp
    src/protocols/surgical_tsn.cpp
    src/defense/motion_cbf_gate.cpp
    src/defense/motion_airgap.cpp
    src/pipeline/guard_engine.cpp
)

add_library(motion_guard SHARED ${LIB_SOURCES})
add_library(motion_guard_static STATIC ${LIB_SOURCES})
set_target_properties(motion_guard_static PROPERTIES OUTPUT_NAME motion_guard)

target_include_directories(motion_guard PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:/home/kami/blackbox-sentinel/include>
    $<BUILD_INTERFACE:/usr/local/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_include_directories(motion_guard_static PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:/home/kami/blackbox-sentinel/include>
    $<BUILD_INTERFACE:/usr/local/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

target_link_libraries(motion_guard PUBLIC
    -Wl,--no-as-needed
    ${BLACKBOX_LIB}
    ${XINFER_LIB}
    -Wl,--as-needed
    Threads::Threads
)

target_link_libraries(motion_guard_static PUBLIC
    -Wl,--no-as-needed
    ${BLACKBOX_LIB}
    ${XINFER_LIB}
    -Wl,--as-needed
    Threads::Threads
)

add_executable(motion-guard-ctl tools/motion_guard_ctl/main.cpp)
target_link_libraries(motion-guard-ctl PRIVATE
    motion_guard
    -Wl,--no-as-needed
    ${BLACKBOX_LIB}
    ${XINFER_LIB}
    -Wl,--as-needed
)

add_executable(aryo-motion tools/aryo_motion/main.cpp)
target_link_libraries(aryo-motion PRIVATE
    motion_guard
    ${SENTINELFS_LIB}
    -Wl,--no-as-needed
    ${BLACKBOX_LIB}
    ${XINFER_LIB}
    -Wl,--as-needed
)

add_library(motion_guard_dissector_plugin SHARED
    tools/sentinel_plugin/motion_guard_plugin.cpp
)
target_link_libraries(motion_guard_dissector_plugin PRIVATE
    motion_guard
    -Wl,--no-as-needed
    ${BLACKBOX_LIB}
    ${XINFER_LIB}
    -Wl,--as-needed
)
if(SentinelCenturyPillars_FOUND)
    target_link_libraries(motion_guard_dissector_plugin PRIVATE
        SentinelCenturyPillars::sentinel_century_pillars
    )
    target_compile_definitions(motion_guard_dissector_plugin PRIVATE
        SENTINEL_HAS_CENTURY_PILLARS=1
    )
endif()
set_target_properties(motion_guard_dissector_plugin PROPERTIES
    PREFIX ""
    OUTPUT_NAME "motion_guard_dissector_plugin"
)

add_executable(bench_latency benchmarks/bench_latency.cpp)
target_link_libraries(bench_latency PRIVATE
    motion_guard
    -Wl,--no-as-needed
    ${BLACKBOX_LIB}
    ${XINFER_LIB}
    -Wl,--as-needed
)

add_executable(bench_apples_to_apples benchmarks/bench_apples_to_apples.cpp)
target_link_libraries(bench_apples_to_apples PRIVATE
    motion_guard
    -Wl,--no-as-needed
    ${BLACKBOX_LIB}
    ${XINFER_LIB}
    -Wl,--as-needed
)
enable_testing()

add_executable(test_ethercat_l2 tests/test_ethercat_l2.cpp)
target_link_libraries(test_ethercat_l2 PRIVATE motion_guard)
add_test(NAME TestEthercatL2 COMMAND test_ethercat_l2)

add_executable(test_canfd_bus tests/test_canfd_bus.cpp)
target_link_libraries(test_canfd_bus PRIVATE motion_guard)
add_test(NAME TestCanfdBus COMMAND test_canfd_bus)

add_executable(test_motion_cbf tests/test_motion_cbf.cpp)
target_link_libraries(test_motion_cbf PRIVATE motion_guard)
add_test(NAME TestMotionCbf COMMAND test_motion_cbf)

add_executable(test_iso15066_ssm_a3 tests/test_iso15066_ssm_a3.cpp)
target_link_libraries(test_iso15066_ssm_a3 PRIVATE motion_guard)
add_test(NAME TestIso15066SsmA3 COMMAND test_iso15066_ssm_a3)

add_executable(test_surgical_tsn tests/test_surgical_tsn.cpp)
target_link_libraries(test_surgical_tsn PRIVATE motion_guard)
add_test(NAME TestSurgicalTsn COMMAND test_surgical_tsn)

add_executable(test_plugin tests/test_sentinel_plugin.cpp)
target_link_libraries(test_plugin PRIVATE
    motion_guard
    -Wl,--no-as-needed
    ${BLACKBOX_LIB}
    ${XINFER_LIB}
    -Wl,--as-needed
    ${CMAKE_DL_LIBS}
)
add_test(NAME TestSentinelPlugin COMMAND test_plugin)

add_executable(test_motion_tier1_tier2_pipeline tests/test_motion_tier1_tier2_pipeline.cpp)
target_link_libraries(test_motion_tier1_tier2_pipeline PRIVATE
    motion_guard
    -Wl,--no-as-needed
    ${BLACKBOX_LIB}
    ${XINFER_LIB}
    -Wl,--as-needed
    ${CMAKE_DL_LIBS}
)
add_test(NAME TestMotionTier1Tier2Pipeline COMMAND test_motion_tier1_tier2_pipeline)

if(SentinelCenturyPillars_FOUND)
    add_executable(test_century_dispatch tests/test_century_dispatch.cpp)
    add_dependencies(test_century_dispatch motion_guard_dissector_plugin)
    target_compile_definitions(test_century_dispatch PRIVATE
        SENTINEL_PLUGIN_PATH="$<TARGET_FILE:motion_guard_dissector_plugin>"
    )
    target_link_libraries(test_century_dispatch PRIVATE
        motion_guard
        SentinelCenturyPillars::sentinel_century_pillars
        ${CMAKE_DL_LIBS}
    )
    add_test(NAME TestCenturyDispatchMotion COMMAND test_century_dispatch)
endif()

install(TARGETS motion_guard motion_guard_static motion-guard-ctl aryo-motion motion_guard_dissector_plugin
    EXPORT MotionGuardTargets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(TARGETS motion_guard_dissector_plugin
    DESTINATION /usr/local/lib/blackbox
)

install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

set(CONFIG_INSTALL_DIR ${CMAKE_INSTALL_LIBDIR}/cmake/MotionGuard)
configure_package_config_file(
    cmake/MotionGuardConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/MotionGuardConfig.cmake
    INSTALL_DESTINATION ${CONFIG_INSTALL_DIR}
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/MotionGuardConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/MotionGuardConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/MotionGuardConfigVersion.cmake
    DESTINATION ${CONFIG_INSTALL_DIR}
)
install(EXPORT MotionGuardTargets
    FILE MotionGuardTargets.cmake
    NAMESPACE MotionGuard::
    DESTINATION ${CONFIG_INSTALL_DIR}
)

configure_file(
    cmake/motion_guard.pc.in
    ${CMAKE_CURRENT_BINARY_DIR}/motion_guard.pc
    @ONLY
)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/motion_guard.pc
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig
)

add_test(NAME TestAryoMotionCentury COMMAND $<TARGET_FILE:aryo-motion> verify-century)
add_test(NAME TestAryoMotionOnnx COMMAND $<TARGET_FILE:aryo-motion> verify-onnx)


# --- L4 Formal Verification CTest Targets (CBMC + Z3) ---
find_program(CBMC_BIN cbmc)
find_program(Z3_BIN z3)
find_package(Python3 COMPONENTS Interpreter QUIET)

if(CBMC_BIN)
    add_test(
        NAME TestCbmcMotionFormal
        COMMAND ${CBMC_BIN}
            -DCB_FORMAL_CBMC=1
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/formal/cbmc_motion_proof.c
            --bounds-check
            --pointer-check
            --signed-overflow-check
            --unsigned-overflow-check
            --undefined-shift-check
            --unwind 66
            --unwinding-assertions
    )
endif()

if(Z3_BIN AND Python3_FOUND)
    add_test(
        NAME TestZ3MotionFormal
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/formal/z3_motion_proof.py
    )
endif()