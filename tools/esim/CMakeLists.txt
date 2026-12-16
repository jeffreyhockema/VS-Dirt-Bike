cmake_minimum_required(VERSION 3.16)
project(esrender CXX)
set(CMAKE_CXX_STANDARD 17)
set(ES ${CMAKE_CURRENT_SOURCE_DIR}/.build/engine-sim CACHE PATH "engine-sim checkout")
set(WFB ${CMAKE_CURRENT_SOURCE_DIR}/.build/wfb CACHE PATH "win_flex_bison folder")
set(SUB ${ES}/dependencies/submodules)
add_compile_definitions(ATG_ENGINE_SIM_PIRANHA_ENABLED _CRT_SECURE_NO_WARNINGS NOMINMAX)
add_compile_options($<$<CXX_COMPILER_ID:MSVC>:/MP> $<$<CXX_COMPILER_ID:MSVC>:/bigobj> $<$<CXX_COMPILER_ID:MSVC>:/W0>)

set(FLEX_EXECUTABLE ${WFB}/win_flex.exe)
set(BISON_EXECUTABLE ${WFB}/win_bison.exe)
find_package(FLEX REQUIRED)
find_package(BISON REQUIRED)
flex_target(lexer ${SUB}/piranha/flex-bison/scanner.l ${CMAKE_CURRENT_BINARY_DIR}/scanner.auto.cpp
    DEFINES_FILE ${CMAKE_CURRENT_BINARY_DIR}/scanner.auto.h)
bison_target(parser ${SUB}/piranha/flex-bison/specification.y ${CMAKE_CURRENT_BINARY_DIR}/parser.auto.cpp
    DEFINES_FILE ${CMAKE_CURRENT_BINARY_DIR}/parser.auto.h)
add_flex_bison_dependency(lexer parser)

file(GLOB PIRANHA_SRC ${SUB}/piranha/src/*.cpp)
add_library(piranha STATIC ${PIRANHA_SRC} ${BISON_parser_OUTPUTS} ${FLEX_lexer_OUTPUTS})
target_include_directories(piranha PUBLIC ${CMAKE_CURRENT_BINARY_DIR}
    ${SUB}/piranha/dependencies/libraries/flex/include ${SUB}/piranha/include)

file(GLOB SCS_SRC ${SUB}/simple-2d-constraint-solver/src/*.cpp)
add_library(scs STATIC ${SCS_SRC})
add_library(csvio STATIC ${SUB}/csv-io/src/information.cpp ${SUB}/csv-io/src/csv_data.cpp)

set(CORE audio_buffer camshaft crankshaft combustion_chamber connecting_rod convolution_filter
    cylinder_bank cylinder_head delay_filter derivative_filter direct_throttle_linkage dynamometer
    engine exhaust_system feedback_comb_filter filter fuel function gas_system gaussian_filter governor
    ignition_module impulse_response intake jitter_filter leveling_filter low_pass_filter part piston
    piston_engine_simulator simulator standard_valvetrain starter_motor synthesizer throttle transmission
    utilities valvetrain vehicle vehicle_drag_constraint vtec_valvetrain)
list(TRANSFORM CORE PREPEND ${ES}/src/)
list(TRANSFORM CORE APPEND .cpp)
add_library(enginesim STATIC ${CORE})
target_include_directories(enginesim PUBLIC ${SUB})
target_link_libraries(enginesim scs csvio)

file(GLOB SCRIPT_SRC ${ES}/scripting/src/*.cpp)
add_library(esscript STATIC ${SCRIPT_SRC})
target_include_directories(esscript PUBLIC ${SUB})
target_link_libraries(esscript enginesim piranha csvio)

add_executable(esrender esrender.cpp)
target_include_directories(esrender PRIVATE ${SUB} ${ES}/..)
target_link_libraries(esrender esscript enginesim piranha scs csvio)
