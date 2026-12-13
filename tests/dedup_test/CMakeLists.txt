# Keep the previous geometry-only matcher isolated from DeduplicatorTest.
add_executable(dedup_test
    dedup_test.cxx
    TranslationDedup.cxx
    TranslationDedup.hxx
)
target_compile_features(dedup_test PRIVATE cxx_std_17)
target_link_libraries(dedup_test PRIVATE Titan::OCC)

titan_add_test(dedup_test dedup_test)
titan_add_test(dedup_mixed dedup_test 1024 mixed)
