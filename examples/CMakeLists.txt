add_executable(fly_mission fly_mission.cpp)
add_executable(mavdump mavdump.cpp)
add_executable(tlog_info tlog_info.cpp)
add_executable(lost_ack_probe lost_ack_probe.cpp)
foreach(t fly_mission mavdump tlog_info lost_ack_probe)
  target_link_libraries(${t} PRIVATE telemetry_engine)
  if(NOT MSVC)
    target_compile_options(${t} PRIVATE -Wall -Wextra)  # also checks the public headers
  endif()
  if(WIN32)
    target_link_libraries(${t} PRIVATE ws2_32)
  endif()
endforeach()

if(TE_BUILD_TESTS)
  # The whole stack end to end: simulator -> pipeline threads -> mission protocol -> flight.
  add_test(NAME fly_mission_sim COMMAND fly_mission --speed 20 --quiet)
endif()
