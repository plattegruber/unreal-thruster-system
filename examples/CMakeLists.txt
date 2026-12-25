foreach(name
    01_point_and_go
    02_allocate_only
    03_dock_moving_target
    04_layout_report
    05_snapshot_replay
    06_gimbal
    07_route
    08_stop_in_time)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE jetselect::jetselect jetselect_strict)
  add_test(NAME example_${name} COMMAND ${name})
endforeach()
