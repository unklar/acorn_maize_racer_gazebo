cmake_minimum_required(VERSION 3.8)
project(acorn_maize_racer_gazebo)

find_package(ament_cmake REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz-plugin REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)

# Keep invisible lidar proxies in sync with animated human actors.
add_library(acorn_actor_proxy SHARED src/actor_proxy.cc)
target_link_libraries(acorn_actor_proxy
  gz-sim::gz-sim
  gz-plugin::gz-plugin
)

# Reactive bending/breaking maize border for the race track.
add_library(acorn_race_maize_border SHARED src/race_maize_border.cc)
target_link_libraries(acorn_race_maize_border
  gz-sim::gz-sim
  gz-plugin::gz-plugin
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
