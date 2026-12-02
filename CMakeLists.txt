cmake_minimum_required(VERSION 3.16)
project(mocap_relay LANGUAGES C CXX)

include(FetchContent)
find_package(Threads REQUIRED)
option(MOCAP_BUILD_RELAY "Build the C++ Web UI and VRPN relay" ON)
if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif()

FetchContent_Declare(mavlink_headers
    URL https://codeload.github.com/mavlink/c_library_v2/tar.gz/c8ced729211dfb304db1bcdedc3a4dee2a482f3e
    URL_HASH SHA256=a56e77f03aebf5139871b46311e4a8bc7febc02bcbb912a2fc0aba3a87bafeac)
FetchContent_MakeAvailable(mavlink_headers)

add_library(mocap_mavlink STATIC mavlink_udp.cpp)
add_library(mocap::mavlink ALIAS mocap_mavlink)
target_compile_features(mocap_mavlink PUBLIC cxx_std_17)
target_include_directories(mocap_mavlink PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(mocap_mavlink SYSTEM PRIVATE "${mavlink_headers_SOURCE_DIR}")

if(MOCAP_BUILD_RELAY)
    set(VRPN_BUILD_CLIENT_LIBRARY ON CACHE BOOL "" FORCE)
    set(VRPN_BUILD_SERVER_LIBRARY OFF CACHE BOOL "" FORCE)
    set(VRPN_BUILD_CLIENTS OFF CACHE BOOL "" FORCE)
    set(VRPN_BUILD_SERVERS OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(vrpn
        URL https://codeload.github.com/vrpn/vrpn/tar.gz/79deb000cc0b47ae49a80c92c78167c02d8a04d8
        URL_HASH SHA256=0515529ff691c763d21ca1b8ac849c3bc64d869933cf14c63240bb68ca6ad51b
        SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.deps/vrpn")
    FetchContent_Declare(cpp_httplib
        URL https://codeload.github.com/yhirose/cpp-httplib/tar.gz/5814e121dfb5049f72a5c3956c3c8961b40da78b
        URL_HASH SHA256=ead583a2d5926519c7dd2f59f7cc4668628578e82a63299ae6d12f007072ee09
        SOURCE_SUBDIR used-as-header-only)
    FetchContent_Declare(json_headers
        URL https://codeload.github.com/nlohmann/json/tar.gz/9cca280a4d0ccf0c08f47a99aa71d1b0e52f8d03
        URL_HASH SHA256=0dbc5e40a01ff142e7e68c03e85247a4dcede2f592d12d3677dee3664d17975a
        SOURCE_SUBDIR used-as-header-only)
    FetchContent_MakeAvailable(vrpn cpp_httplib json_headers)

    add_library(mocap_vrpn STATIC vrpn_pose.cpp)
    add_library(mocap::vrpn ALIAS mocap_vrpn)
    target_compile_features(mocap_vrpn PUBLIC cxx_std_17)
    target_include_directories(mocap_vrpn PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
    target_include_directories(mocap_vrpn SYSTEM PRIVATE
        "${vrpn_SOURCE_DIR}" "${vrpn_BINARY_DIR}" "${vrpn_SOURCE_DIR}/quat")
    target_link_libraries(mocap_vrpn PRIVATE vrpn quat Threads::Threads)

    add_executable(mocap-relay relay.cpp)
    target_include_directories(mocap-relay SYSTEM PRIVATE
        "${cpp_httplib_SOURCE_DIR}" "${json_headers_SOURCE_DIR}/single_include")
    target_link_libraries(mocap-relay PRIVATE mocap::mavlink mocap::vrpn Threads::Threads)
endif()
