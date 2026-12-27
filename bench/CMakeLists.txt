add_executable(bench_ring bench_ring.cpp)
add_executable(bench_parser bench_parser.cpp)
add_executable(bench_pipeline bench_pipeline.cpp)
foreach(t bench_ring bench_parser bench_pipeline)
  target_link_libraries(${t} PRIVATE telemetry_engine)
endforeach()

# Optional: compare against the reference C library when it is available (same switch as the
# cross-validation tests).
if(TE_BUILD_XVAL AND MAVLINK_C_LIBRARY_DIR)
  target_include_directories(bench_parser SYSTEM PRIVATE ${MAVLINK_C_LIBRARY_DIR})
  target_compile_definitions(bench_parser PRIVATE TE_BENCH_WITH_REFERENCE=1)
  if(NOT MSVC)
    target_compile_options(bench_parser PRIVATE -Wno-address-of-packed-member)
  endif()
endif()
