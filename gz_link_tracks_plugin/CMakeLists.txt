cmake_minimum_required(VERSION 3.10.2 FATAL_ERROR)

project(gz_link_tracks_plugin)

if(POLICY CMP0100)
  cmake_policy(SET CMP0100 NEW)
endif()

# Find Gazebo Sim
find_package(gz-sim8 REQUIRED)
set(GZ_SIM_VER ${gz-sim8_VERSION_MAJOR})

# Find other Gazebo packages
find_package(gz-plugin2 REQUIRED COMPONENTS register)
set(GZ_PLUGIN_VER ${gz-plugin2_VERSION_MAJOR})

find_package(gz-common5 REQUIRED)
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
# Try different package names as they vary across distributions
# find_package(OGRE-Next QUIET COMPONENTS HlmsPbs)
find_package(OGRE-Next QUIET COMPONENTS HlmsPbs HlmsTerra)
if(NOT OGRE-Next_FOUND)
  find_package(OGRE QUIET COMPONENTS HlmsPbs)
endif()

set(HAVE_OGRE_TERRA FALSE)

# If OGRE package found, use its include directories
if(OGRE-Next_FOUND OR OGRE_FOUND)
  if(OGRE-Next_FOUND)
    set(OGRE_INCLUDE_DIRS ${OGRE-Next_INCLUDE_DIRS})
    # Also add component-specific include directories if available
    if(OGRE-Next_HlmsPbs_INCLUDE_DIRS)
      list(APPEND OGRE_INCLUDE_DIRS ${OGRE-Next_HlmsPbs_INCLUDE_DIRS})
    endif()
    if(OGRE-Next_HlmsTerra_INCLUDE_DIRS)
      list(APPEND OGRE_INCLUDE_DIRS ${OGRE-Next_HlmsTerra_INCLUDE_DIRS})
      set(HAVE_OGRE_TERRA TRUE)
    endif()

    set(OGRE_LIBRARIES ${OGRE-Next_LIBRARIES})
    # message(STATUS "Found OGRE-Next: ${OGRE-Next_INCLUDE_DIRS}")
    message(STATUS "Found OGRE-Next: ${OGRE_INCLUDE_DIRS}")
    else()
    message(STATUS "Found OGRE: ${OGRE_INCLUDE_DIRS}")
  endif()
else()
  # Fallback: try to find OGRE headers in common locations
  # Include ROS Jazzy vendor path for Gazebo Sim Harmonic installations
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
    # Search for Hlms component headers in subdirectories
    # OGRE-Next typically places these in Hlms/Pbs/ and Hlms/Terra/ subdirectories
    # OGRE-Next places these in Hlms/Common/, Hlms/Pbs/, and Hlms/Terra/ subdirectories
    
    # Hlms/Common contains shared infrastructure like OgreHlmsBufferManager.h
    find_path(OGRE_HLMSCOMMON_INCLUDE_DIR OgreHlmsBufferManager.h
      PATHS ${OGRE_INCLUDE_DIR}
      PATH_SUFFIXES Hlms/Common Hlms
      NO_DEFAULT_PATH
    )
    if(OGRE_HLMSCOMMON_INCLUDE_DIR)
      list(APPEND OGRE_INCLUDE_DIRS ${OGRE_HLMSCOMMON_INCLUDE_DIR})
      message(STATUS "Found OGRE HlmsCommon headers at: ${OGRE_HLMSCOMMON_INCLUDE_DIR}")
    else()
      message(WARNING "OGRE HlmsCommon headers not found in ${OGRE_INCLUDE_DIR}/Hlms/Common")
    endif()
    
    # Hlms/Pbs contains PBR material headers

    find_path(OGRE_HLMSPBS_INCLUDE_DIR OgreHlmsPbs.h
      PATHS ${OGRE_INCLUDE_DIR}
      PATH_SUFFIXES Hlms/Pbs Hlms
      NO_DEFAULT_PATH
    )
    if(OGRE_HLMSPBS_INCLUDE_DIR)
      list(APPEND OGRE_INCLUDE_DIRS ${OGRE_HLMSPBS_INCLUDE_DIR})
      message(STATUS "Found OGRE HlmsPbs headers at: ${OGRE_HLMSPBS_INCLUDE_DIR}")
    else()
      message(WARNING "OGRE HlmsPbs headers not found in ${OGRE_INCLUDE_DIR}/Hlms/Pbs")
    endif()
        # Hlms/Terra contains terrain material headers
    find_path(OGRE_HLMSTERRA_INCLUDE_DIR OgreHlmsTerra.h
      PATHS ${OGRE_INCLUDE_DIR}
      PATH_SUFFIXES Hlms/Terra Hlms
      NO_DEFAULT_PATH
    )
    if(OGRE_HLMSTERRA_INCLUDE_DIR)
      list(APPEND OGRE_INCLUDE_DIRS ${OGRE_HLMSTERRA_INCLUDE_DIR})
      message(STATUS "Found OGRE HlmsTerra headers at: ${OGRE_HLMSTERRA_INCLUDE_DIR}")
      set(HAVE_OGRE_TERRA TRUE)
    else()
      message(WARNING "OGRE HlmsTerra headers not found in ${OGRE_INCLUDE_DIR}/Hlms/Terra")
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
# Server System Plugin - LinkTracksSystem
# Tracks wheel link positions and publishes UV coordinates
#===============================================================================
add_library(LinkTracksSystem SHARED
  src/LinkTracksSystem.cc
)

target_include_directories(LinkTracksSystem PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(LinkTracksSystem
  gz-sim${GZ_SIM_VER}::gz-sim${GZ_SIM_VER}
  gz-plugin${GZ_PLUGIN_VER}::gz-plugin${GZ_PLUGIN_VER}
  gz-common${GZ_COMMON_VER}::gz-common${GZ_COMMON_VER}
  gz-transport${GZ_TRANSPORT_VER}::gz-transport${GZ_TRANSPORT_VER}
  gz-msgs${GZ_MSGS_VER}::gz-msgs${GZ_MSGS_VER}
  gz-math${GZ_MATH_VER}::gz-math${GZ_MATH_VER}
)

#===============================================================================
# GUI Plugin - LinkTracksGui
# Renders wheel tracks as texture indentations using OGRE 2
#===============================================================================
add_library(LinkTracksGui SHARED
  src/LinkTracksGui.cc
  include/LinkTracksGui.hh
  gui/LinkTracksGui.qrc
)

target_include_directories(LinkTracksGui PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${OGRE_INCLUDE_DIRS}
)

if(HAVE_OGRE_TERRA)
  target_compile_definitions(LinkTracksGui PRIVATE HAVE_OGRE_TERRA=1)
  message(STATUS "LinkTracksGui: OGRE HlmsTerra support enabled for terrain material binding")
else()
  message(STATUS "LinkTracksGui: OGRE HlmsTerra headers not found (expected on ROS 2 Jazzy)")
  message(STATUS "LinkTracksGui: Wheel tracks will render using PBS material binding instead")
endif()

# Ensure visibility of typeinfo symbols for plugin loading
target_compile_options(LinkTracksGui PRIVATE
  -fvisibility=default
)

target_link_libraries(LinkTracksGui
  gz-sim${GZ_SIM_VER}::gz-sim${GZ_SIM_VER}
  gz-gui${GZ_GUI_VER}::gz-gui${GZ_GUI_VER}
  gz-plugin${GZ_PLUGIN_VER}::gz-plugin${GZ_PLUGIN_VER}
  gz-common${GZ_COMMON_VER}::gz-common${GZ_COMMON_VER}
  gz-transport${GZ_TRANSPORT_VER}::gz-transport${GZ_TRANSPORT_VER}
  gz-msgs${GZ_MSGS_VER}::gz-msgs${GZ_MSGS_VER}
  gz-math${GZ_MATH_VER}::gz-math${GZ_MATH_VER}
  gz-rendering${GZ_RENDERING_VER}::gz-rendering${GZ_RENDERING_VER}
  gz-rendering${GZ_RENDERING_VER}::gz-rendering${GZ_RENDERING_VER}-ogre2
)

#===============================================================================
# Installation
#===============================================================================

# Install system plugin
install(TARGETS LinkTracksSystem
  LIBRARY DESTINATION lib/gz-sim-${GZ_SIM_VER}/plugins
)

# Install GUI plugin
install(TARGETS LinkTracksGui
  LIBRARY DESTINATION lib/gz-gui-${GZ_GUI_VER}/plugins
)

# Install headers (optional, for development)
install(DIRECTORY include/
  DESTINATION include
)
