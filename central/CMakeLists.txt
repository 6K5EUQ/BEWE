cmake_minimum_required(VERSION 3.16)
project(bewe_central)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(bewe_central
    central_main.cpp
    central_server.cpp
    central_mission_archive.cpp
    emitter_db.cpp
    info_parse.cpp
    cold_store.cpp
)
target_include_directories(bewe_central PRIVATE . ${CMAKE_SOURCE_DIR}/../src)
find_package(ZLIB REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZSTD REQUIRED libzstd)   # CHANNEL_SYNC zstd (v13)
target_include_directories(bewe_central PRIVATE ${ZSTD_INCLUDE_DIRS})
target_link_libraries(bewe_central PRIVATE pthread ZLIB::ZLIB ${ZSTD_LIBRARIES})
target_compile_options(bewe_central PRIVATE -O2)

# Debug symbols split into bewe_central.debug; the binary keeps only a debuglink.
target_compile_options(bewe_central PRIVATE -g)
add_custom_command(TARGET bewe_central POST_BUILD
    COMMAND objcopy --only-keep-debug $<TARGET_FILE:bewe_central> $<TARGET_FILE:bewe_central>.debug
    COMMAND objcopy --strip-debug --add-gnu-debuglink=$<TARGET_FILE:bewe_central>.debug $<TARGET_FILE:bewe_central>
    VERBATIM)
