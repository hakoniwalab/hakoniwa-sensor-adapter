cmake_minimum_required(VERSION 3.16)

project(hakoniwa_sensor_adapter LANGUAGES CXX)

add_library(hakoniwa_sensor_adapter INTERFACE)

target_include_directories(hakoniwa_sensor_adapter
    INTERFACE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(hakoniwa_sensor_adapter
    INTERFACE
        cxx_std_17
)

# Engine-neutral rigid-body and mounting-pose helpers used by sensor hosts.
add_library(hakoniwa_sensor_adapter_host STATIC src/host/sensor_host.cpp)
target_link_libraries(hakoniwa_sensor_adapter_host PUBLIC hakoniwa_sensor_adapter)
target_compile_features(hakoniwa_sensor_adapter_host PUBLIC cxx_std_17)
set_target_properties(hakoniwa_sensor_adapter_host PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The reference implementation (true values only; see
# include/hakoniwa/sensor_adapter/reference/). Optional: it needs nlohmann/json
# (header-only), found as a package or given as a directory. The interface
# library above needs nothing.
set(HAKONIWA_SENSOR_ADAPTER_NLOHMANN_JSON_INCLUDE_DIR "" CACHE PATH
    "Directory that contains nlohmann/json.hpp (when nlohmann_json is not installed as a package)")
find_package(nlohmann_json 3 QUIET)
if(nlohmann_json_FOUND OR EXISTS "${HAKONIWA_SENSOR_ADAPTER_NLOHMANN_JSON_INCLUDE_DIR}/nlohmann/json.hpp")
    add_library(hakoniwa_sensor_adapter_reference STATIC src/reference/reference_implementation.cpp)
    target_link_libraries(hakoniwa_sensor_adapter_reference PUBLIC hakoniwa_sensor_adapter)
    if(nlohmann_json_FOUND)
        target_link_libraries(hakoniwa_sensor_adapter_reference PUBLIC nlohmann_json::nlohmann_json)
    else()
        target_include_directories(hakoniwa_sensor_adapter_reference PUBLIC
            ${HAKONIWA_SENSOR_ADAPTER_NLOHMANN_JSON_INCLUDE_DIR})
    endif()
    set_target_properties(hakoniwa_sensor_adapter_reference PROPERTIES POSITION_INDEPENDENT_CODE ON)

    # Sensor logs for hosts (include/hakoniwa/sensor_adapter/host/sensor_log.hpp).
    add_library(hakoniwa_sensor_adapter_log STATIC src/host/sensor_log.cpp)
    target_link_libraries(hakoniwa_sensor_adapter_log PUBLIC hakoniwa_sensor_adapter)
    target_compile_features(hakoniwa_sensor_adapter_log PUBLIC cxx_std_17)
    if(nlohmann_json_FOUND)
        target_link_libraries(hakoniwa_sensor_adapter_log PRIVATE nlohmann_json::nlohmann_json)
    else()
        target_include_directories(hakoniwa_sensor_adapter_log PRIVATE
            ${HAKONIWA_SENSOR_ADAPTER_NLOHMANN_JSON_INCLUDE_DIR})
    endif()
    set_target_properties(hakoniwa_sensor_adapter_log PROPERTIES POSITION_INDEPENDENT_CODE ON)

    # Finds implementations by name and opens their shared libraries, for hosts
    # (include/hakoniwa/sensor_adapter/host/implementation_loader.hpp).
    add_library(hakoniwa_sensor_adapter_loader STATIC src/host/implementation_loader.cpp)
    target_link_libraries(hakoniwa_sensor_adapter_loader PUBLIC hakoniwa_sensor_adapter PRIVATE ${CMAKE_DL_LIBS})
    target_compile_features(hakoniwa_sensor_adapter_loader PUBLIC cxx_std_17)
    if(nlohmann_json_FOUND)
        target_link_libraries(hakoniwa_sensor_adapter_loader PRIVATE nlohmann_json::nlohmann_json)
    else()
        target_include_directories(hakoniwa_sensor_adapter_loader PRIVATE
            ${HAKONIWA_SENSOR_ADAPTER_NLOHMANN_JSON_INCLUDE_DIR})
    endif()
    set_target_properties(hakoniwa_sensor_adapter_loader PROPERTIES POSITION_INDEPENDENT_CODE ON)
endif()

# For implementations: makes the shared library a host opens by name.
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/HakoniwaSensorAdapterImplementationLibrary.cmake)

option(
    HAKONIWA_SENSOR_ADAPTER_BUILD_TESTS
    "Build standalone sensor-adapter contract tests"
    OFF
)

if(HAKONIWA_SENSOR_ADAPTER_BUILD_TESTS)
    enable_testing()

    add_executable(imu_sensor_adapter_contract_test test/imu_sensor_adapter_contract.cpp)
    target_link_libraries(imu_sensor_adapter_contract_test PRIVATE hakoniwa_sensor_adapter)
    add_test(NAME imu_sensor_adapter_contract COMMAND imu_sensor_adapter_contract_test)

    add_executable(mag_baro_gps_adapter_contract_test test/mag_baro_gps_adapter_contract.cpp)
    target_link_libraries(mag_baro_gps_adapter_contract_test PRIVATE hakoniwa_sensor_adapter)
    add_test(NAME mag_baro_gps_adapter_contract COMMAND mag_baro_gps_adapter_contract_test)

    add_executable(update_period_contract_test test/update_period_contract.cpp)
    target_link_libraries(update_period_contract_test PRIVATE hakoniwa_sensor_adapter)
    add_test(NAME update_period_contract COMMAND update_period_contract_test)

    add_executable(sensor_host_test test/sensor_host_test.cpp)
    target_link_libraries(sensor_host_test PRIVATE hakoniwa_sensor_adapter_host)
    add_test(NAME sensor_host COMMAND sensor_host_test)

    if(TARGET hakoniwa_sensor_adapter_log)
        add_executable(sensor_log_test test/sensor_log_test.cpp)
        target_link_libraries(sensor_log_test PRIVATE hakoniwa_sensor_adapter_log)
        add_test(NAME sensor_log COMMAND sensor_log_test)
    endif()

    add_executable(range_image_adapter_contract_test test/range_image_adapter_contract.cpp)
    target_link_libraries(range_image_adapter_contract_test PRIVATE hakoniwa_sensor_adapter)
    add_test(NAME range_image_adapter_contract COMMAND range_image_adapter_contract_test)

    add_executable(camera_frame_adapter_contract_test test/camera_frame_adapter_contract.cpp)
    target_link_libraries(camera_frame_adapter_contract_test PRIVATE hakoniwa_sensor_adapter)
    add_test(NAME camera_frame_adapter_contract COMMAND camera_frame_adapter_contract_test)

    add_executable(force_torque_adapter_contract_test test/force_torque_adapter_contract.cpp)
    target_link_libraries(force_torque_adapter_contract_test PRIVATE hakoniwa_sensor_adapter)
    add_test(NAME force_torque_adapter_contract COMMAND force_torque_adapter_contract_test)

    add_executable(joint_sensor_adapter_contract_test test/joint_sensor_adapter_contract.cpp)
    target_link_libraries(joint_sensor_adapter_contract_test PRIVATE hakoniwa_sensor_adapter)
    add_test(NAME joint_sensor_adapter_contract COMMAND joint_sensor_adapter_contract_test)

    add_executable(touch_sensor_adapter_contract_test test/touch_sensor_adapter_contract.cpp)
    target_link_libraries(touch_sensor_adapter_contract_test PRIVATE hakoniwa_sensor_adapter)
    add_test(NAME touch_sensor_adapter_contract COMMAND touch_sensor_adapter_contract_test)

    add_executable(sensor_adapter_implementation_contract_test test/sensor_adapter_implementation_contract.cpp)
    target_link_libraries(sensor_adapter_implementation_contract_test PRIVATE hakoniwa_sensor_adapter)
    add_test(NAME sensor_adapter_implementation_contract COMMAND sensor_adapter_implementation_contract_test)

    add_executable(ray_caster_provider_contract_test test/ray_caster_provider_contract.cpp)
    target_link_libraries(ray_caster_provider_contract_test PRIVATE hakoniwa_sensor_adapter)
    add_test(NAME ray_caster_provider_contract COMMAND ray_caster_provider_contract_test)

    # The external sensor plugin interface is C: a fake plugin in C, loaded by a C++ host.
    enable_language(C)
    add_library(fake_external_sensor_plugin MODULE test/external_sensor_plugin/fake_plugin.c)
    target_link_libraries(fake_external_sensor_plugin PRIVATE hakoniwa_sensor_adapter)
    set_target_properties(fake_external_sensor_plugin PROPERTIES C_VISIBILITY_PRESET hidden)
    add_executable(external_sensor_plugin_contract_test test/external_sensor_plugin_contract.cpp)
    target_link_libraries(external_sensor_plugin_contract_test PRIVATE hakoniwa_sensor_adapter ${CMAKE_DL_LIBS})
    target_compile_definitions(external_sensor_plugin_contract_test
        PRIVATE HAKO_FAKE_PLUGIN_PATH="$<TARGET_FILE:fake_external_sensor_plugin>")
    add_dependencies(external_sensor_plugin_contract_test fake_external_sensor_plugin)
    add_test(NAME external_sensor_plugin_contract COMMAND external_sensor_plugin_contract_test)

    if(TARGET hakoniwa_sensor_adapter_loader)
        # Fake implementations as shared libraries. first and second have a class of the same name
        # with different sizes, and so has the library linked into the test program (a shared one
        # where that needs no export list). version_one has the old table layout.
        add_executable(implementation_loader_test test/implementation_loader_test.cpp)
        target_link_libraries(implementation_loader_test PRIVATE hakoniwa_sensor_adapter_loader)
        target_compile_definitions(implementation_loader_test
            PRIVATE LOADER_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}" LOADER_TEST_SUFFIX="${CMAKE_SHARED_MODULE_SUFFIX}")
        if(WIN32)
            add_library(fake_in_program STATIC test/implementation_loader/fake_implementation.cpp)
        else()
            add_library(fake_in_program SHARED test/implementation_loader/fake_implementation.cpp)
        endif()
        target_link_libraries(fake_in_program PUBLIC hakoniwa_sensor_adapter)
        target_compile_definitions(fake_in_program PRIVATE FAKE_NAME=in_program FAKE_IN_PROGRAM)
        target_link_libraries(implementation_loader_test PRIVATE fake_in_program)
        foreach(_fake first second version_one bad_version bad_name bad_abi no_table)
            add_library(fake_${_fake} STATIC test/implementation_loader/fake_implementation.cpp)
            target_link_libraries(fake_${_fake} PUBLIC hakoniwa_sensor_adapter)
            string(TOUPPER ${_fake} _kind)
            target_compile_definitions(fake_${_fake} PRIVATE FAKE_NAME=${_fake} FAKE_${_kind})
            set_target_properties(fake_${_fake} PROPERTIES POSITION_INDEPENDENT_CODE ON)
            set(_offers)
            if(_fake STREQUAL "second")
                set(_offers RAY_CASTER HOST_MODEL)
            endif()
            hakoniwa_sensor_adapter_add_implementation_library(loader_${_fake}
                NAME ${_fake} LIBRARIES fake_${_fake} ${_offers})
            set_target_properties(loader_${_fake} PROPERTIES
                LIBRARY_OUTPUT_DIRECTORY $<1:${CMAKE_CURRENT_BINARY_DIR}/loader>)
            add_dependencies(implementation_loader_test loader_${_fake})
        endforeach()
        add_test(NAME implementation_loader COMMAND implementation_loader_test)
        if(UNIX AND CMAKE_NM)
            add_test(NAME implementation_library_exports
                COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DAPPLE=${APPLE} -DEXPECTED=4
                    -DLIBRARY=$<TARGET_FILE:loader_second>
                    -P ${CMAKE_CURRENT_SOURCE_DIR}/test/implementation_loader/check_exports.cmake)
        endif()
    endif()

    if(TARGET hakoniwa_sensor_adapter_reference)
        hakoniwa_sensor_adapter_add_implementation_library(loader_reference
            NAME reference LIBRARIES hakoniwa_sensor_adapter_reference SENSOR_STATE)
        add_executable(sensor_state_contract_test test/sensor_state_contract.cpp)
        target_link_libraries(sensor_state_contract_test PRIVATE
            hakoniwa_sensor_adapter_reference hakoniwa_sensor_adapter_loader)
        target_compile_definitions(sensor_state_contract_test PRIVATE
            STATE_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}"
            STATE_REFERENCE_LIBRARY="$<TARGET_FILE:loader_reference>"
            STATE_FIRST_LIBRARY="$<TARGET_FILE:loader_first>")
        add_dependencies(sensor_state_contract_test loader_reference loader_first)
        add_test(NAME sensor_state_contract COMMAND sensor_state_contract_test)

        add_executable(reference_implementation_test test/reference_implementation_test.cpp)
        target_link_libraries(reference_implementation_test PRIVATE hakoniwa_sensor_adapter_reference)
        target_compile_definitions(reference_implementation_test
            PRIVATE REFERENCE_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}")
        add_test(NAME reference_implementation COMMAND reference_implementation_test)

        add_executable(reference_rangefinder_test test/reference_rangefinder_test.cpp)
        target_link_libraries(reference_rangefinder_test PRIVATE hakoniwa_sensor_adapter_reference)
        target_compile_definitions(reference_rangefinder_test
            PRIVATE REFERENCE_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}")
        add_test(NAME reference_rangefinder COMMAND reference_rangefinder_test)
    else()
        message(STATUS "nlohmann/json not found: the reference implementation and its tests are skipped")
    endif()

    # Schema examples and sensor definitions in docs/spec (needs Python with jsonschema).
    find_package(Python3 COMPONENTS Interpreter)
    if(Python3_Interpreter_FOUND)
        execute_process(COMMAND ${Python3_EXECUTABLE} -c "import jsonschema"
            RESULT_VARIABLE _hako_jsonschema_missing OUTPUT_QUIET ERROR_QUIET)
        if(_hako_jsonschema_missing EQUAL 0)
            add_test(NAME sensor_definition_schema
                COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_sensor_definition.py --self-test)
            add_test(NAME implementation_libraries_schema
                COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/implementation_libraries_schema_test.py)
        else()
            message(STATUS "jsonschema not found: the schema tests are skipped")
        endif()
    endif()
endif()
