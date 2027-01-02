# Builds the ROS-free core library of mipi_cam with plain CMake (spec B1, B2).
# Reached from CMakeLists.txt when HOBOT_MIPI_CAM_PURE_BUILD is ON; the rest
# of that file, which needs ROS, is then never reached. Nothing here may look
# for or reference a ROS package.
#
# Only X5 has a pure build for now (spec F2); say so here instead of failing
# further down in some file.

# The implementation directory of the board: src/x5, src/s100 or src/s600,
# with the sensor list each of them carries (as the ROS builds pick them).
if(NOT DEFINED PLATFORM_X5 AND NOT DEFINED PLATFORM_S100 AND NOT DEFINED PLATFORM_S600)
  if(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
    set(PLATFORM_X5 ON)
  endif()
endif()
if(PLATFORM_X5)
  set(MIPI_PLATFORM x5)
  add_definitions(-DPLATFORM_X5)
elseif(PLATFORM_S100)
  set(MIPI_PLATFORM s100)
  add_definitions(-DPLATFORM_S100)
elseif(PLATFORM_S600)
  set(MIPI_PLATFORM s600)
  add_definitions(-DPLATFORM_S600)
else()
  message(FATAL_ERROR
    "mipi_cam_core: the pure build needs one of X5, S100, S600")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

set(HOBOT_MIPI_CAM_CORE_VERSION 0.1.0)

find_package(Threads REQUIRED)
find_package(hobot_core REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d imgcodecs)

# The video pipeline and camera SDK of the X5 (hbn_*, hbn_camera_*,
# hb_mem_*). Their libraries are not in the default link path, so each is
# looked up where the sysroot keeps it. They have to come from that
# directory: usr/lib holds a different libvpf.so, for geographic projections.
set(HOBOT_MIPI_VENDOR_LIBS)
if(PLATFORM_X5)
  set(MIPI_VENDOR_LIBS hbmem cam vpf)
else()
  # S100 and S600, as their ROS builds link them
  set(MIPI_VENDOR_LIBS cam vpf)
endif()
foreach(lib IN ITEMS ${MIPI_VENDOR_LIBS})
  find_library(HOBOT_MIPI_${lib}_LIBRARY ${lib}
    PATHS "${CMAKE_SYSROOT}/usr/hobot/lib"
    NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
  if(NOT HOBOT_MIPI_${lib}_LIBRARY)
    message(FATAL_ERROR "lib${lib} not found under ${CMAKE_SYSROOT}/usr/hobot/lib")
  endif()
  list(APPEND HOBOT_MIPI_VENDOR_LIBS "${HOBOT_MIPI_${lib}_LIBRARY}")
endforeach()
# jsoncpp comes with the package, built for the X5.
set(HOBOT_MIPI_JSONCPP "${CMAKE_CURRENT_SOURCE_DIR}/deps/jsoncpp/lib/libjsoncpp.a")
if(NOT EXISTS "${HOBOT_MIPI_JSONCPP}")
  message(FATAL_ERROR "the bundled jsoncpp is missing: ${HOBOT_MIPI_JSONCPP}")
endif()

# The business code of the package, compiled without ROS, plus the facade
# over it. The node, the IMU and the standalone main of the package are not
# part of it. HOBOT_MIPI_CAM_CORE_BUILD is what makes the shared sources
# stand on hobot_core instead of ROS.
add_library(mipi_cam_core SHARED
  src/core/camera.cpp
  src/hobot_mipi_cam.cpp
  src/hobot_mipi_cap.cpp
  src/${MIPI_PLATFORM}/hobot_mipi_cap_iml.cpp
  src/${MIPI_PLATFORM}/hobot_mipi_factory.cpp
  src/hobot_mipi_calibration.cpp
  src/${MIPI_PLATFORM}/sensor/vp_sensors.c
)
# the sensor drivers this platform carries
file(GLOB MIPI_SENSOR_CONFIGS
  "${CMAKE_CURRENT_SOURCE_DIR}/src/${MIPI_PLATFORM}/sensor/*.c")
list(FILTER MIPI_SENSOR_CONFIGS EXCLUDE REGEX "vp_sensors\\.c$")
target_sources(mipi_cam_core PRIVATE ${MIPI_SENSOR_CONFIGS})
add_library(mipi_cam_core::camera ALIAS mipi_cam_core)
set_target_properties(mipi_cam_core PROPERTIES
  EXPORT_NAME camera
  VERSION ${HOBOT_MIPI_CAM_CORE_VERSION}
  SOVERSION 0
  # Symbols are hidden by default; the public API is exported explicitly.
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON
  C_VISIBILITY_PRESET hidden)

# The order is the one of the ROS build: the platform's sensor dir comes
# before the root
# of the package, because both hold a vp_sensors.h and only the first is the
# one for the X5. They are system include directories, so that the existing
# headers do not fail the facade's -Werror with warnings of their own.
target_include_directories(mipi_cam_core SYSTEM
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/${MIPI_PLATFORM}/sensor
    ${CMAKE_CURRENT_SOURCE_DIR}/include/${MIPI_PLATFORM}
    # the headers the platform's iml needs from the sysroot
    ${CMAKE_SYSROOT}/usr/include/cjson
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/deps/jsoncpp/include
    "${CMAKE_SYSROOT}/usr/hobot/include")
target_compile_definitions(mipi_cam_core
  PRIVATE HOBOT_MIPI_CAM_CORE_BUILD)
# The existing sources keep the warnings they always had; the facade is held
# to the standard of hobot_core.
set_source_files_properties(src/core/camera.cpp PROPERTIES COMPILE_OPTIONS
  "-Wall;-Wextra;-Wpedantic;-Wshadow;-Werror")
target_link_libraries(mipi_cam_core
  PUBLIC hobot_core::hobot_core
  PRIVATE
    Threads::Threads
    ${HOBOT_MIPI_VENDOR_LIBS}
    ${HOBOT_MIPI_JSONCPP}
    yaml-cpp
    ${OpenCV_LIBS}
    ${CMAKE_DL_LIBS})

# Install the library, its public headers and a CMake package, so that a
# consumer does find_package(mipi_cam_core) and links mipi_cam_core::camera.
include(CMakePackageConfigHelpers)
include(GNUInstallDirs)
install(TARGETS mipi_cam_core EXPORT mipi_cam_coreTargets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(DIRECTORY include/hobot/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/hobot)
install(EXPORT mipi_cam_coreTargets
  FILE mipi_cam_coreTargets.cmake
  NAMESPACE mipi_cam_core::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mipi_cam_core)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/mipi_cam_coreConfigVersion.cmake
  VERSION ${HOBOT_MIPI_CAM_CORE_VERSION}
  COMPATIBILITY SameMajorVersion)
# The vendor libraries are referenced by the paths they were found at, which
# are those of this build host's sysroot.
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/mipi_cam_coreConfig.cmake
  "include(CMakeFindDependencyMacro)\n"
  "find_dependency(Threads)\n"
  "find_dependency(hobot_core)\n"
  "include(\${CMAKE_CURRENT_LIST_DIR}/mipi_cam_coreTargets.cmake)\n")
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/mipi_cam_coreConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/mipi_cam_coreConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mipi_cam_core)
