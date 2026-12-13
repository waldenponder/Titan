include("${CMAKE_CURRENT_LIST_DIR}/SDK.cmake")

add_library(titan_osg INTERFACE)
add_library(Titan::OSG ALIAS titan_osg)

if(WIN32)
    titan_windows_sdk_paths(osg osg-3.7.0)
    set(osg_include "${osg_root}/include")
    set(osg_suffix "")
    if(CMAKE_BUILD_TYPE STREQUAL "Debug")
        set(osg_suffix "d")
    endif()
    target_compile_definitions(titan_osg INTERFACE NOMINMAX WIN32_LEAN_AND_MEAN)
    titan_link_sdk(titan_osg "${osg_sdk}" "${osg_suffix}" osgViewer osgGA osgDB osgUtil osg OpenThreads)
else()
    find_package(OpenSceneGraph REQUIRED COMPONENTS osgViewer osgGA osgDB osgUtil)
    set(osg_include "${OPENSCENEGRAPH_INCLUDE_DIRS}")
    target_link_libraries(titan_osg INTERFACE ${OPENSCENEGRAPH_LIBRARIES})
endif()

message(STATUS "OSG headers: ${osg_include}")
target_include_directories(titan_osg SYSTEM INTERFACE ${osg_include})
find_package(OpenGL REQUIRED)
target_link_libraries(titan_osg INTERFACE OpenGL::GL)
titan_check_sdk_version(OSG 3.7 "${osg_include}" [[
    #include <osg/Version>
    static_assert(OPENSCENEGRAPH_MAJOR_VERSION == 3 && OPENSCENEGRAPH_MINOR_VERSION == 7,
                  "OSG 3.7 required");
]])
