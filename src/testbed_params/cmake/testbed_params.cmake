# testbed_params.cmake: gives a C++ target a generated <package>/params.hpp built from params.yaml.

# --- Inputs ---
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(TESTBED_PARAMS_SCRIPT ${CMAKE_CURRENT_LIST_DIR}/../testbed_params/cpp_header.py)
# repository root params.yaml, unless TESTBED_PARAMS points elsewhere
if(DEFINED ENV{TESTBED_PARAMS})
    set(TESTBED_PARAMS_YAML $ENV{TESTBED_PARAMS})
else()
    get_filename_component(TESTBED_PARAMS_YAML ${CMAKE_CURRENT_LIST_DIR}/../../../params.yaml ABSOLUTE)
endif()

# --- Header generation ---
function(testbed_params_header target)
    set(out_dir ${CMAKE_CURRENT_BINARY_DIR}/testbed_params/include)
    set(header ${out_dir}/${PROJECT_NAME}/params.hpp)
    file(MAKE_DIRECTORY ${out_dir}/${PROJECT_NAME})
    execute_process(
        COMMAND ${Python3_EXECUTABLE} ${TESTBED_PARAMS_SCRIPT} ${TESTBED_PARAMS_YAML} ${PROJECT_NAME} ${header}
        RESULT_VARIABLE result)
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "testbed_params: could not generate ${header} from ${TESTBED_PARAMS_YAML}")
    endif()
    # re-run CMake (and so regenerate the header) whenever params.yaml changes
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${TESTBED_PARAMS_YAML} ${TESTBED_PARAMS_SCRIPT})
    target_include_directories(${target} PUBLIC $<BUILD_INTERFACE:${out_dir}>)
    # installed beside the package's own headers, so dependent packages find it too
    install(FILES ${header} DESTINATION include/${PROJECT_NAME}/${PROJECT_NAME})
endfunction()
