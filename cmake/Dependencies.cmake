include("${CMAKE_CURRENT_LIST_DIR}/OCC.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/OSG.cmake")

option(TITAN_USE_TBB "Use oneTBB for shape deduplication" ON)
if(TITAN_USE_TBB)
    include("${CMAKE_CURRENT_LIST_DIR}/OneTBB.cmake")
else()
    message(STATUS "ShapeDeduplicator: OCCT thread pool")
endif()
