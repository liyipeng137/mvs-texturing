file (GLOB HEADERS "*.h")
file (GLOB SOURCES "[^_]*.cpp")

set(LIBRARY tex)
find_package(Threads REQUIRED)
# Based on jpcy/xatlas f700c77, with indexed chart searches for large meshes.
set(XATLAS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/xatlas")
add_library(${LIBRARY} STATIC ${SOURCES} "${XATLAS_DIR}/xatlas.cpp")
target_include_directories(${LIBRARY} PRIVATE "${XATLAS_DIR}" ${PNG_INCLUDE_DIRS})
set_property(TARGET ${LIBRARY} PROPERTY INTERPROCEDURAL_OPTIMIZATION True)
add_dependencies(${LIBRARY} ext_mve ext_rayint ext_eigen ext_mapmap)
target_link_libraries(${LIBRARY} -lmve -lmve_util ${JPEG_LIBRARIES} ${PNG_LIBRARIES} ${TIFF_LIBRARIES} TBB::tbb Threads::Threads)
install(TARGETS ${LIBRARY} ARCHIVE DESTINATION lib)
