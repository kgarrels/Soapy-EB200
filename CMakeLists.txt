cmake_minimum_required(VERSION 3.16)
project(SoapyEB200 VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_package(SoapySDR "0.8" CONFIG REQUIRED)
find_package(Threads REQUIRED)
# Boost.Endian is header-only; libboost-headers has no CMake config, so just find the headers
find_path(BOOST_ENDIAN_INCLUDE_DIR boost/endian/buffers.hpp REQUIRED)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -Wno-unused-parameter)
endif()

# Protocol and SCPI code, shared by the module and the tests
add_library(eb200_core STATIC
    src/Eb200Protocol.cpp
    src/ScpiClient.cpp
    src/Net.cpp
)
target_include_directories(eb200_core PUBLIC src)
target_include_directories(eb200_core SYSTEM PRIVATE ${BOOST_ENDIAN_INCLUDE_DIR})
set_target_properties(eb200_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(eb200_core PUBLIC Threads::Threads)

SOAPY_SDR_MODULE_UTIL(
    TARGET eb200Support
    SOURCES
        src/Registration.cpp
        src/SoapyEB200.cpp
        src/Streaming.cpp
    LIBRARIES
        eb200_core
)

include(CTest)
if(BUILD_TESTING)
    add_executable(test_protocol tests/test_protocol.cpp)
    target_link_libraries(test_protocol PRIVATE eb200_core)
    add_test(NAME protocol COMMAND test_protocol)
endif()
