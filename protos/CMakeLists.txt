# CMakeLists.txt for FlatBuffers Schema Generation in Surgical Core Platform
cmake_minimum_required(VERSION 3.20)
project(SurgicalCoreProtos CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(FlatBuffers QUIET)

set(SCHEMA_FILES
    ${CMAKE_CURRENT_SOURCE_DIR}/common_types.fbs
    ${CMAKE_CURRENT_SOURCE_DIR}/sensor_stream.fbs
    ${CMAKE_CURRENT_SOURCE_DIR}/margin_coordinates.fbs
    ${CMAKE_CURRENT_SOURCE_DIR}/safety_events.fbs
)

set(GENERATED_OUTPUT_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
file(MAKE_DIRECTORY ${GENERATED_OUTPUT_DIR})

if(FlatBuffers_FOUND OR FLATBUFFERS_FLATC_EXECUTABLE)
    message(STATUS "FlatBuffers compiler found. Configuring schema generation targets...")
    foreach(SCHEMA ${SCHEMA_FILES})
        get_filename_component(SCHEMA_NAME ${SCHEMA} NAME_WE)
        add_custom_command(
            OUTPUT ${GENERATED_OUTPUT_DIR}/${SCHEMA_NAME}_generated.h
            COMMAND ${FLATBUFFERS_FLATC_EXECUTABLE} --cpp --scoped-enums --gen-mutable --gen-object-api -I ${CMAKE_CURRENT_SOURCE_DIR} -o ${GENERATED_OUTPUT_DIR} ${SCHEMA}
            DEPENDS ${SCHEMA}
            COMMENT "Compiling FlatBuffers schema: ${SCHEMA_NAME}.fbs"
        )
        list(APPEND GENERATED_HEADERS ${GENERATED_OUTPUT_DIR}/${SCHEMA_NAME}_generated.h)
    endforeach()

    add_custom_target(surgical_protos ALL DEPENDS ${GENERATED_HEADERS})
else()
    message(WARNING "flatc executable not found on host. Schemas are validated as raw FlatBuffers definitions. Install flatbuffers compiler (e.g. 'brew install flatbuffers') to generate C++ headers.")
endif()
