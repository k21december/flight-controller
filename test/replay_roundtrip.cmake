# Record a closed-loop run, replay its sensor CSV open loop, and require the
# replayed estimates to match the live ones byte for byte.
execute_process(COMMAND ${SIM} --record RESULT_VARIABLE r OUTPUT_QUIET)
if(NOT r EQUAL 0)
  message(FATAL_ERROR "fc_sim --record failed: ${r}")
endif()
execute_process(COMMAND ${SIM} --replay sim/output/sensors.csv RESULT_VARIABLE r)
if(NOT r EQUAL 0)
  message(FATAL_ERROR "fc_sim --replay failed: ${r}")
endif()
execute_process(COMMAND ${CMAKE_COMMAND} -E compare_files
  sim/output/estimates_live.csv sim/output/estimates_replay.csv RESULT_VARIABLE r)
if(NOT r EQUAL 0)
  message(FATAL_ERROR "replayed estimates differ from the live run")
endif()
