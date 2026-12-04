cmake_minimum_required(VERSION 3.19)
project(swarm_geometry)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(swarm_interfaces REQUIRED)
include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/ProjectWarnings.cmake")

file(READ "${CMAKE_CURRENT_SOURCE_DIR}/swarm_geometry/vip_windy_solo_v1.json" site_profile)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/swarm_geometry/vip_windy_solo_v1.json")
string(JSON profile_field_count LENGTH "${site_profile}")
math(EXPR last_profile_field "${profile_field_count} - 1")
foreach(field_index RANGE ${last_profile_field})
  string(JSON field MEMBER "${site_profile}" ${field_index})
  string(JSON field_type TYPE "${site_profile}" "${field}")
  string(JSON field_value GET "${site_profile}" "${field}")
  if(field_type STREQUAL "STRING")
    string(APPEND profile_fields "inline constexpr std::string_view ${field} = \"${field_value}\";\n")
  elseif(field_type STREQUAL "NUMBER")
    string(APPEND profile_fields "inline constexpr double ${field} = ${field_value};\n")
  else()
    message(FATAL_ERROR "Unexpected value type for site profile field ${field}")
  endif()
endforeach()
configure_file(include/swarm_geometry/site_profile.hpp.in
  "${CMAKE_CURRENT_BINARY_DIR}/include/swarm_geometry/site_profile.hpp" @ONLY)

add_library(swarm_geometry src/geography.cpp)
target_include_directories(swarm_geometry PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
target_compile_features(swarm_geometry PUBLIC cxx_std_17)
enable_project_cpp_diagnostics(swarm_geometry)
ament_target_dependencies(swarm_geometry SYSTEM swarm_interfaces)
install(TARGETS swarm_geometry EXPORT swarm_geometryTargets ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(FILES include/swarm_geometry/geography.hpp
  "${CMAKE_CURRENT_BINARY_DIR}/include/swarm_geometry/site_profile.hpp"
  DESTINATION include/swarm_geometry)
ament_python_install_package(${PROJECT_NAME})
install(FILES swarm_geometry/vip_windy_solo_v1.json
  DESTINATION "${PYTHON_INSTALL_DIR}/swarm_geometry")
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_geography test/test_geography.cpp)
  enable_project_cpp_diagnostics(test_geography)
  target_link_libraries(test_geography swarm_geometry)
  ament_add_pytest_test(test_geography_python test/test_geography.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
endif()
ament_export_targets(swarm_geometryTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(swarm_interfaces)
ament_package()
