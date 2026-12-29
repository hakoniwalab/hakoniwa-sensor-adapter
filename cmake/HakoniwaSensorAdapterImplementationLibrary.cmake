# hakoniwa_sensor_adapter_add_implementation_library(<target> NAME <implementation name>
#     LIBRARIES <library>... [RAY_CASTER] [HOST_MODEL] [SENSOR_STATE])
#
# Makes the shared library of an implementation, for hosts that open it by name
# (host/implementation_loader.hpp), from the static libraries that define it. RAY_CASTER,
# HOST_MODEL and SENSOR_STATE export the corresponding optional entry points.
#
# The library shows its entry points and nothing else. Another library in the program may have classes
# of the same names; on Linux, a library that shows its own takes those of the program instead.
# The static libraries need POSITION_INDEPENDENT_CODE.
function(hakoniwa_sensor_adapter_add_implementation_library target)
    cmake_parse_arguments(PARSE_ARGV 1 _arg "RAY_CASTER;HOST_MODEL;SENSOR_STATE" "NAME" "LIBRARIES")
    if(NOT _arg_NAME MATCHES "^[A-Za-z_][A-Za-z0-9_]*$" OR NOT _arg_LIBRARIES OR _arg_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR "${target}: give NAME <implementation name> and LIBRARIES <library>...")
    endif()
    set(_entries hako_sensor_adapter_implementation_${_arg_NAME} hako_sensor_adapter_abi_${_arg_NAME})
    if(_arg_RAY_CASTER)
        list(APPEND _entries hako_ray_caster_provider_${_arg_NAME})
    endif()
    if(_arg_HOST_MODEL)
        list(APPEND _entries hako_sensor_host_model_${_arg_NAME})
    endif()
    if(_arg_SENSOR_STATE)
        list(APPEND _entries hako_sensor_state_provider_${_arg_NAME})
    endif()

    # A library needs a source of its own; the entry points come from the static libraries.
    set(_source ${CMAKE_CURRENT_BINARY_DIR}/${target}_library.cpp)
    file(GENERATE OUTPUT ${_source} CONTENT "// ${target}: made from static libraries.\n")
    add_library(${target} MODULE ${_source})
    set_target_properties(${target} PROPERTIES PREFIX "" LINKER_LANGUAGE CXX)
    target_link_libraries(${target} PRIVATE ${_arg_LIBRARIES})

    if(WIN32)
        string(REPLACE ";" "\n    " _names "${_entries}")
        file(GENERATE OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${target}.def CONTENT "EXPORTS\n    ${_names}\n")
        target_sources(${target} PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/${target}.def)
    elseif(APPLE)
        foreach(_entry IN LISTS _entries)
            target_link_options(${target} PRIVATE "LINKER:-u,_${_entry}" "LINKER:-exported_symbol,_${_entry}")
        endforeach()
    else()
        string(REPLACE ";" "; " _names "${_entries}")
        set(_map ${CMAKE_CURRENT_BINARY_DIR}/${target}.map)
        file(GENERATE OUTPUT ${_map} CONTENT "{\n    global: ${_names};\n    local: *;\n};\n")
        foreach(_entry IN LISTS _entries)
            target_link_options(${target} PRIVATE "LINKER:-u,${_entry}" "LINKER:--require-defined=${_entry}")
        endforeach()
        target_link_options(${target} PRIVATE "LINKER:--version-script=${_map}")
        set_target_properties(${target} PROPERTIES LINK_DEPENDS ${_map})
    endif()
endfunction()
