#ifndef ACORN_GAZEBO_GZ_COMPAT_HPP
#define ACORN_GAZEBO_GZ_COMPAT_HPP

// Bridges the Gazebo plugin-registration macro difference between the
// newer gz-plugin packages (Garden/Harmonic, used on Jazzy and Lyrical) and
// Gazebo Fortress (ignition-gazebo6/ignition-plugin1, used on Humble).
// The gz::sim/gz::math headers and namespaces are available on all three.
#include <gz/plugin/Register.hh>

#if ACORN_GZ_IGNITION_ERA
  #define ACORN_GZ_MSG ignmsg
  #define ACORN_GZ_WARN ignwarn
  #define ACORN_GZ_ERR ignerr
  #define ACORN_GZ_ADD_PLUGIN(...) IGNITION_ADD_PLUGIN(__VA_ARGS__)
  #define ACORN_GZ_ADD_PLUGIN_ALIAS(...) IGNITION_ADD_PLUGIN_ALIAS(__VA_ARGS__)
#else
  #define ACORN_GZ_MSG gzmsg
  #define ACORN_GZ_WARN gzwarn
  #define ACORN_GZ_ERR gzerr
  #define ACORN_GZ_ADD_PLUGIN(...) GZ_ADD_PLUGIN(__VA_ARGS__)
  #define ACORN_GZ_ADD_PLUGIN_ALIAS(...) GZ_ADD_PLUGIN_ALIAS(__VA_ARGS__)
#endif

#endif  // ACORN_GAZEBO_GZ_COMPAT_HPP
