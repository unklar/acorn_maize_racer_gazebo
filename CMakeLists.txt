cmake_minimum_required(VERSION 3.8)
project(acorn_maize_racer_gazebo)

find_package(ament_cmake REQUIRED)

# Locate the ROS distro's Gazebo generation:
# - Lyrical vendor packages expose gz-sim/gz-plugin aliases
# - Jazzy/Harmonic exposes gz-sim8 / gz-plugin2
# - Humble/Fortress exposes ignition-gazebo6 / ignition-plugin1
find_package(gz-sim QUIET)
if(gz-sim_FOUND)
  set(ACORN_GZ_SIM_TARGET gz-sim::gz-sim)
  set(ACORN_GZ_PLUGIN_TARGET gz-plugin::gz-plugin)
  set(ACORN_GZ_IGNITION_ERA 0)
else()
  find_package(gz-sim8 QUIET)
  if(gz-sim8_FOUND)
    set(ACORN_GZ_SIM_TARGET gz-sim8::gz-sim8)
    set(ACORN_GZ_PLUGIN_TARGET gz-plugin2::gz-plugin2)
    set(ACORN_GZ_IGNITION_ERA 0)
  else()
    find_package(ignition-gazebo6 REQUIRED)
    set(ACORN_GZ_SIM_TARGET ignition-gazebo6::ignition-gazebo6)
    set(ACORN_GZ_PLUGIN_TARGET ignition-plugin1::ignition-plugin1)
    set(ACORN_GZ_IGNITION_ERA 1)
  endif()
endif()

# Keep invisible lidar proxies in sync with animated human actors.
add_library(acorn_actor_proxy SHARED src/actor_proxy.cc)
target_link_libraries(acorn_actor_proxy
  ${ACORN_GZ_SIM_TARGET}
  ${ACORN_GZ_PLUGIN_TARGET}
)
target_compile_definitions(acorn_actor_proxy PRIVATE
  ACORN_GZ_IGNITION_ERA=${ACORN_GZ_IGNITION_ERA}
)

# Reactive bending/breaking maize border for the race track.
add_library(acorn_race_maize_border SHARED src/race_maize_border.cc)
target_link_libraries(acorn_race_maize_border
  ${ACORN_GZ_SIM_TARGET}
  ${ACORN_GZ_PLUGIN_TARGET}
)
target_compile_definitions(acorn_race_maize_border PRIVATE
  ACORN_GZ_IGNITION_ERA=${ACORN_GZ_IGNITION_ERA}
)

install(TARGETS acorn_actor_proxy acorn_race_maize_border
  LIBRARY DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  worlds
  urdf
  rviz
  meshes
  models
  textures
  assets
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/depth_image_converter.py
  scripts/generate_acorn_sdf.py
  scripts/roboteq_sim_bridge.py
  scripts/generate_race_track.py
  scripts/make_cubemap_dds.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/generate_maize_field.py
  scripts/maize_geometry.py
  scripts/maize_models.py
  scripts/lidar_backend.py
  scripts/race_track_geometry.py
  scripts/race_track_border.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/acorn_maize_racer_gazebo.sh.in")
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/acorn_maize_racer_gazebo.dsv.in")

ament_package()
