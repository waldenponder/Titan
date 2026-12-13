add_library(ShapeDeduplicator STATIC
    ShapeDeduplicator.cpp
    ShapeDeduplicator.h
)
target_include_directories(ShapeDeduplicator PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_features(ShapeDeduplicator PUBLIC cxx_std_17)
target_link_libraries(ShapeDeduplicator PUBLIC Titan::OCC)
if(TARGET Titan::TBB)
    target_link_libraries(ShapeDeduplicator PRIVATE Titan::TBB)
    target_compile_definitions(ShapeDeduplicator PRIVATE TITAN_USE_TBB)
endif()
