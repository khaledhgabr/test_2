cmake_minimum_required(VERSION 3.10.2 FATAL_ERROR)

project(gz_mesh_tracks_plugin)

if(POLICY CMP0100)
  cmake_policy(SET CMP0100 NEW)
endif()

# Find Gazebo Sim
find_package(gz-sim8 REQUIRED)
set(GZ_SIM_VER ${gz-sim8_VERSION_MAJOR})

# Find other Gazebo packages
find_package(gz-plugin2 REQUIRED COMPONENTS register)
set(GZ_PLUGIN_VER ${gz-plugin2_VERSION_MAJOR})

find_package(gz-common5 REQUIRED COMPONENTS graphics)
set(GZ_COMMON_VER ${gz-common5_VERSION_MAJOR})

find_package(gz-transport13 REQUIRED)
set(GZ_TRANSPORT_VER ${gz-transport13_VERSION_MAJOR})

find_package(gz-msgs10 REQUIRED)
set(GZ_MSGS_VER ${gz-msgs10_VERSION_MAJOR})

find_package(gz-math7 REQUIRED)
set(GZ_MATH_VER ${gz-math7_VERSION_MAJOR})

find_package(gz-gui8 REQUIRED)
set(GZ_GUI_VER ${gz-gui8_VERSION_MAJOR})

find_package(gz-rendering8 REQUIRED COMPONENTS ogre2)
set(GZ_RENDERING_VER ${gz-rendering8_VERSION_MAJOR})

# Find OGRE-Next (OGRE 2.x) for direct GPU texture manipulation
find_package(OGRE-Next QUIET COMPONENTS HlmsPbs)
if(NOT OGRE-Next_FOUND)
  find_package(OGRE QUIET COMPONENTS HlmsPbs)
endif()

# If OGRE package found, use its include directories
if(OGRE-Next_FOUND OR OGRE_FOUND)
  if(OGRE-Next_FOUND)
    set(OGRE_INCLUDE_DIRS ${OGRE-Next_INCLUDE_DIRS})
    if(OGRE-Next_HlmsPbs_INCLUDE_DIRS)
      list(APPEND OGRE_INCLUDE_DIRS ${OGRE-Next_HlmsPbs_INCLUDE_DIRS})
    endif()
    set(OGRE_LIBRARIES ${OGRE-Next_LIBRARIES})
    message(STATUS "Found OGRE-Next: ${OGRE_INCLUDE_DIRS}")
  else()
    message(STATUS "Found OGRE: ${OGRE_INCLUDE_DIRS}")
  endif()
else()
  # Fallback: try to find OGRE headers in common locations
  find_path(OGRE_INCLUDE_DIR OgreRoot.h
    PATHS
      /opt/ros/jazzy/opt/gz_ogre_next_vendor/include/OGRE-Next
      /usr/include/OGRE-Next
      /usr/include/OGRE
      /usr/local/include/OGRE-Next
      /usr/local/include/OGRE
    PATH_SUFFIXES OGRE-Next OGRE
  )
  if(OGRE_INCLUDE_DIR)
    set(OGRE_INCLUDE_DIRS ${OGRE_INCLUDE_DIR})
    message(STATUS "Found OGRE headers at: ${OGRE_INCLUDE_DIR}")

    # Search for Hlms component headers
    find_path(OGRE_HLMSCOMMON_INCLUDE_DIR OgreHlmsBufferManager.h
      PATHS ${OGRE_INCLUDE_DIR}
      PATH_SUFFIXES Hlms/Common Hlms
      NO_DEFAULT_PATH
    )
    if(OGRE_HLMSCOMMON_INCLUDE_DIR)
      list(APPEND OGRE_INCLUDE_DIRS ${OGRE_HLMSCOMMON_INCLUDE_DIR})
      message(STATUS "Found OGRE HlmsCommon headers at: ${OGRE_HLMSCOMMON_INCLUDE_DIR}")
    endif()

    find_path(OGRE_HLMSPBS_INCLUDE_DIR OgreHlmsPbs.h
      PATHS ${OGRE_INCLUDE_DIR}
      PATH_SUFFIXES Hlms/Pbs Hlms
      NO_DEFAULT_PATH
    )
    if(OGRE_HLMSPBS_INCLUDE_DIR)
      list(APPEND OGRE_INCLUDE_DIRS ${OGRE_HLMSPBS_INCLUDE_DIR})
      message(STATUS "Found OGRE HlmsPbs headers at: ${OGRE_HLMSPBS_INCLUDE_DIR}")
    endif()
  else()
    message(WARNING "OGRE-Next headers not found. GPU texture features may not compile.")
  endif()
endif()

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Enable automoc for Qt
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

#===============================================================================
# Server System Plugin - MeshTracksSystem
# Tracks wheel link positions and publishes UV coordinates for mesh terrain
#===============================================================================
add_library(MeshTracksSystem SHARED
  src/MeshTracksSystem.cc
)

target_include_directories(MeshTracksSystem PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(MeshTracksSystem
  gz-sim${GZ_SIM_VER}::gz-sim${GZ_SIM_VER}
  gz-plugin${GZ_PLUGIN_VER}::gz-plugin${GZ_PLUGIN_VER}
  gz-common${GZ_COMMON_VER}::gz-common${GZ_COMMON_VER}
  gz-transport${GZ_TRANSPORT_VER}::gz-transport${GZ_TRANSPORT_VER}
  gz-msgs${GZ_MSGS_VER}::gz-msgs${GZ_MSGS_VER}
  gz-math${GZ_MATH_VER}::gz-math${GZ_MATH_VER}
)

#===============================================================================
# System Plugin - MeshTracksVisual
# Renders wheel tracks using SceneUpdate events (inspired by asv_wave_sim)
# This is the recommended approach for track visualization
#===============================================================================
add_library(MeshTracksVisual SHARED
  src/MeshTracksVisual.cc
)

target_include_directories(MeshTracksVisual PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${OGRE_INCLUDE_DIRS}
)

# Ensure visibility of typeinfo symbols for plugin loading
target_compile_options(MeshTracksVisual PRIVATE
  -fvisibility=default
)

target_link_libraries(MeshTracksVisual
  gz-sim${GZ_SIM_VER}::gz-sim${GZ_SIM_VER}
  gz-plugin${GZ_PLUGIN_VER}::gz-plugin${GZ_PLUGIN_VER}
  gz-common${GZ_COMMON_VER}::gz-common${GZ_COMMON_VER}
  gz-transport${GZ_TRANSPORT_VER}::gz-transport${GZ_TRANSPORT_VER}
  gz-msgs${GZ_MSGS_VER}::gz-msgs${GZ_MSGS_VER}
  gz-math${GZ_MATH_VER}::gz-math${GZ_MATH_VER}
  gz-rendering${GZ_RENDERING_VER}::gz-rendering${GZ_RENDERING_VER}
  gz-rendering${GZ_RENDERING_VER}::gz-rendering${GZ_RENDERING_VER}-ogre2
)

#===============================================================================
# GUI Plugin - MeshTracksGui
# Renders wheel tracks as texture overlays on mesh terrain using OGRE 2
# (Alternative approach using GUI event filter)
#===============================================================================
add_library(MeshTracksGui SHARED
  src/MeshTracksGui.cc
  include/MeshTracksGui.hh
  gui/MeshTracksGui.qrc
)

target_include_directories(MeshTracksGui PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${OGRE_INCLUDE_DIRS}
)

# Ensure visibility of typeinfo symbols for plugin loading
target_compile_options(MeshTracksGui PRIVATE
  -fvisibility=default
)

target_link_libraries(MeshTracksGui
  gz-sim${GZ_SIM_VER}::gz-sim${GZ_SIM_VER}
  gz-gui${GZ_GUI_VER}::gz-gui${GZ_GUI_VER}
  gz-plugin${GZ_PLUGIN_VER}::gz-plugin${GZ_PLUGIN_VER}
  gz-common${GZ_COMMON_VER}::gz-common${GZ_COMMON_VER}
  gz-common${GZ_COMMON_VER}::gz-common${GZ_COMMON_VER}-graphics
  gz-transport${GZ_TRANSPORT_VER}::gz-transport${GZ_TRANSPORT_VER}
  gz-msgs${GZ_MSGS_VER}::gz-msgs${GZ_MSGS_VER}
  gz-math${GZ_MATH_VER}::gz-math${GZ_MATH_VER}
  gz-rendering${GZ_RENDERING_VER}::gz-rendering${GZ_RENDERING_VER}
  gz-rendering${GZ_RENDERING_VER}::gz-rendering${GZ_RENDERING_VER}-ogre2
)

#===============================================================================
# System Plugin - TrackOverlayVisual
# Renders wheel tracks using custom shaders and overlay mesh
# Inspired by asv_wave_sim approach but implemented independently
#===============================================================================
add_library(TrackOverlayVisual SHARED
  src/TrackOverlayVisual.cc
)

target_include_directories(TrackOverlayVisual PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${OGRE_INCLUDE_DIRS}
)

# Ensure visibility of typeinfo symbols for plugin loading
target_compile_options(TrackOverlayVisual PRIVATE
  -fvisibility=default
)

target_link_libraries(TrackOverlayVisual
  gz-sim${GZ_SIM_VER}::gz-sim${GZ_SIM_VER}
  gz-plugin${GZ_PLUGIN_VER}::gz-plugin${GZ_PLUGIN_VER}
  gz-common${GZ_COMMON_VER}::gz-common${GZ_COMMON_VER}
  gz-common${GZ_COMMON_VER}::gz-common${GZ_COMMON_VER}-graphics
  gz-transport${GZ_TRANSPORT_VER}::gz-transport${GZ_TRANSPORT_VER}
  gz-msgs${GZ_MSGS_VER}::gz-msgs${GZ_MSGS_VER}
  gz-math${GZ_MATH_VER}::gz-math${GZ_MATH_VER}
  gz-rendering${GZ_RENDERING_VER}::gz-rendering${GZ_RENDERING_VER}
  gz-rendering${GZ_RENDERING_VER}::gz-rendering${GZ_RENDERING_VER}-ogre2
)

#===============================================================================
# Installation
#===============================================================================

# Install system plugins
install(TARGETS MeshTracksSystem MeshTracksVisual TrackOverlayVisual
  LIBRARY DESTINATION lib/gz-sim-${GZ_SIM_VER}/plugins
)

# Install GUI plugin
install(TARGETS MeshTracksGui
  LIBRARY DESTINATION lib/gz-gui-${GZ_GUI_VER}/plugins
)

# Install headers (optional, for development)
install(DIRECTORY include/
  DESTINATION include
)

# Install shader files
install(DIRECTORY shaders/
  DESTINATION share/gz_mesh_tracks_plugin/shaders
)
