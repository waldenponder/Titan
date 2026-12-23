set(GERBER_PARSER_ROOT "D:/3rd/gerber-parser" CACHE PATH "gerber-parser checkout")
set(parser_dir "${GERBER_PARSER_ROOT}/src/parser/src")
# Compile the parser without the upstream image renderer and CLI dependencies.
file(GLOB_RECURSE parser_sources CONFIGURE_DEPENDS
    "${parser_dir}/gerber_parser/*.cpp" "${parser_dir}/log/*.cpp")
# Upstream discards the parse result and may return a partial board. Adapt the
# build copy only, keeping the external checkout unchanged.
set(impl "${parser_dir}/gerber_parser/gerber_parser_impl.cpp")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${impl}")
file(READ "${impl}" original)
string(REPLACE "const auto ret = ParseGerber();"
    "const auto ret = ParseGerber(); if (!ret) gerber_.reset();" checked "${original}")
if(checked STREQUAL original)
    message(FATAL_ERROR "Check gerber-parser error handling for this version")
endif()
list(REMOVE_ITEM parser_sources "${impl}")
file(CONFIGURE OUTPUT gerber_parser_impl.cpp CONTENT "${checked}" @ONLY)
add_library(GerberParser STATIC ${parser_sources} "${CMAKE_CURRENT_BINARY_DIR}/gerber_parser_impl.cpp"
    GerberDocument.cpp GerberDocument.h)
target_include_directories(GerberParser PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(GerberParser SYSTEM PRIVATE
    "${parser_dir}" "${parser_dir}/engine" "${parser_dir}/gerber_parser")
target_compile_features(GerberParser PUBLIC cxx_std_17)
target_link_libraries(GerberParser PUBLIC Titan::Clipper2)
if(MSVC)
    target_compile_options(GerberParser PRIVATE /utf-8)
endif()
