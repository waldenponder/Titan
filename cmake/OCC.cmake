include("${CMAKE_CURRENT_LIST_DIR}/SDK.cmake")

add_library(titan_occ INTERFACE)
add_library(Titan::OCC ALIAS titan_occ)

set(occ_components TKBO TKMesh TKPrim TKTopAlgo TKBRep TKGeomBase TKG3d TKG2d TKMath TKernel)
if(WIN32)
    titan_windows_sdk_paths(occ occt-7.5.3p5)
    find_path(occ_include Standard_Version.hxx PATHS "${occ_root}/include"
        PATH_SUFFIXES opencascade NO_DEFAULT_PATH NO_CACHE REQUIRED)
    titan_link_sdk(titan_occ "${occ_sdk}" "" ${occ_components})
else()
    find_package(OpenCASCADE CONFIG REQUIRED COMPONENTS FoundationClasses ModelingData ModelingAlgorithms)
    set(occ_include "${OpenCASCADE_INCLUDE_DIR}")
    target_link_libraries(titan_occ INTERFACE ${occ_components})
endif()

message(STATUS "OCC headers: ${occ_include}")
target_include_directories(titan_occ SYSTEM INTERFACE "${occ_include}")
titan_check_sdk_version(OCCT 7.5 "${occ_include}" [[
    #include <Standard_Version.hxx>
    static_assert(OCC_VERSION_MAJOR == 7 && OCC_VERSION_MINOR == 5, "OCCT 7.5 required");
]])
