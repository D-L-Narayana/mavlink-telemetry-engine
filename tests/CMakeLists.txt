add_executable(te_tests
  test_main.cpp
  test_ring.cpp
  test_parser.cpp
  test_messages.cpp
  test_pipeline.cpp
  test_geo.cpp
  test_sim.cpp
  test_mission_transfer.cpp
)
target_link_libraries(te_tests PRIVATE telemetry_engine)
target_include_directories(te_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
if(NOT MSVC)
  target_compile_options(te_tests PRIVATE -Wall -Wextra)  # also checks the public headers
endif()
if(TE_SANITIZE)
  target_compile_definitions(te_tests PRIVATE TE_TEST_SANITIZED=1)
endif()
add_test(NAME te_tests COMMAND te_tests)

if(TE_BUILD_XVAL)
  add_executable(te_xval_tests test_main.cpp test_xval.cpp)
  target_link_libraries(te_xval_tests PRIVATE telemetry_engine)
  target_include_directories(te_xval_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_include_directories(te_xval_tests SYSTEM PRIVATE ${MAVLINK_C_LIBRARY_DIR})
  if(NOT MSVC)
    target_compile_options(te_xval_tests PRIVATE -Wno-address-of-packed-member)
  endif()
  add_test(NAME te_xval_tests COMMAND te_xval_tests)
endif()
