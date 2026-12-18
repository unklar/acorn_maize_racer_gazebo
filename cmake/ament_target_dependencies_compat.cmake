# Compatibility shim for ROS 2 distributions where ament_target_dependencies()
# has been removed (for example ROS 2 Lyrical).
#
# The upstream acorn_differential_drive and roboteq_driver packages use the
# older macro. Pass this file via:
#
#   colcon build --cmake-args \
#     -DCMAKE_PROJECT_INCLUDE=/path/to/ament_target_dependencies_compat.cmake
#
# It is a no-op on distributions that still provide the macro.

if(NOT COMMAND ament_target_dependencies)
  function(ament_target_dependencies target)
    foreach(dep ${ARGN})
      if(TARGET ${dep}::${dep})
        target_link_libraries(${target} ${dep}::${dep})
      elseif(TARGET ${dep})
        target_link_libraries(${target} ${dep})
      else()
        if(NOT DEFINED ${dep}_INCLUDE_DIRS AND NOT DEFINED ${dep}_LIBRARIES)
          find_package(${dep} QUIET)
        endif()
        if(DEFINED ${dep}_INCLUDE_DIRS)
          target_include_directories(${target} PUBLIC ${${dep}_INCLUDE_DIRS})
        endif()
        if(DEFINED ${dep}_LIBRARIES)
          target_link_libraries(${target} ${${dep}_LIBRARIES})
        endif()
        if(DEFINED ${dep}_DEFINITIONS)
          target_compile_definitions(${target} PUBLIC ${${dep}_DEFINITIONS})
        endif()
      endif()
    endforeach()
  endfunction()
endif()
