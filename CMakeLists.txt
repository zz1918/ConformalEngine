cmake_minimum_required(VERSION 3.20)
project(ConformalEarthEngine CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(EMSCRIPTEN)
    file(GLOB_RECURSE CORE_SOURCES CONFIGURE_DEPENDS "core/src/*.cpp")
    add_executable(engine ${CORE_SOURCES})
    set_target_properties(engine PROPERTIES OUTPUT_NAME "engine" SUFFIX ".js")
    target_include_directories(engine PRIVATE core/include)
    target_compile_options(engine PRIVATE -O3 -msimd128)
    target_link_options(engine PRIVATE
        -O3
        -msimd128
        --bind
        -sALLOW_MEMORY_GROWTH=1
        -sMODULARIZE=1
        -sEXPORT_ES6=1
        -sEXPORT_NAME="createConformalEngine"
        -sENVIRONMENT=web
    )
else()
    add_library(conformal_core STATIC
        core/src/ConformalCube.cpp
        core/src/HaloExchange.cpp
        core/src/QuadtreeSDF.cpp
        core/src/SphericalHarm.cpp
        core/src/ShallowWater.cpp
        core/src/EngineAPI.cpp
    )
    target_include_directories(conformal_core PUBLIC core/include)

    add_executable(build_assets tools/build_earth_assets.cpp)
    target_link_libraries(build_assets PRIVATE conformal_core)

    enable_testing()
    add_executable(test_conformality tests/test_conformality.cpp)
    target_link_libraries(test_conformality PRIVATE conformal_core)
    add_test(NAME ConformalityTests COMMAND test_conformality)

    add_executable(test_codec tests/test_codec.cpp)
    target_link_libraries(test_codec PRIVATE conformal_core)
    add_test(NAME CodecTests COMMAND test_codec WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})

    add_executable(test_atmosphere tests/test_atmosphere.cpp)
    target_link_libraries(test_atmosphere PRIVATE conformal_core)
    add_test(NAME AtmosphereTests COMMAND test_atmosphere)

    add_executable(test_engine_api tests/test_engine_api.cpp)
    target_link_libraries(test_engine_api PRIVATE conformal_core)
    add_test(NAME EngineAPITests COMMAND test_engine_api WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
endif()
