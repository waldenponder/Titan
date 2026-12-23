cmake_minimum_required(VERSION 3.22)
if(POLICY CMP0141)
    cmake_policy(SET CMP0141 NEW)
    set(CMAKE_MSVC_DEBUG_INFORMATION_FORMAT "$<$<CONFIG:Debug,RelWithDebInfo>:Embedded>")
endif()
project(Titan LANGUAGES CXX)

option(BUILD_TESTING "Build Titan regression tests" ON)
include(cmake/Dependencies.cmake)

# The bundled LLVM linker can
# write the PDB without relying on a machine-wide MSVC PDB service.
if(MSVC AND CMAKE_BUILD_TYPE MATCHES "^(Debug|RelWithDebInfo)$" AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.29)
    find_program(TITAN_LLD lld-link HINTS "$ENV{VCINSTALLDIR}/Tools/Llvm/x64/bin")
    if(TITAN_LLD)
        set(CMAKE_CXX_USING_LINKER_LLD "${TITAN_LLD}")
        set(CMAKE_LINKER_TYPE LLD)
        add_link_options(/INCREMENTAL:NO)
    endif()
endif()

if(BUILD_TESTING)
    enable_testing()
    include(cmake/Testing.cmake)
endif()

# Keep binaries at the preset root when targets live in subdirectories.
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")

add_subdirectory(src/ShapeDeduplicator)
add_subdirectory(src/GerberParser)
add_subdirectory(src/DeduplicatorTest)
add_subdirectory(src/GerberViewer)

if(BUILD_TESTING)
    add_subdirectory(tests/TestShapeDeduplicator)
    add_subdirectory(tests/TestGerberParser)
    add_subdirectory(tests/TestCurvedShapes)
    add_subdirectory(tests/dedup_test)
endif()
