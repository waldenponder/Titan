add_executable(DeduplicatorTest
    main.cxx
    OsgMesh.cxx
    OsgMesh.hxx
)
target_link_libraries(DeduplicatorTest PRIVATE ShapeDeduplicator Titan::OSG)

if(BUILD_TESTING)
    titan_add_test(dedup_scene DeduplicatorTest --check)
endif()
