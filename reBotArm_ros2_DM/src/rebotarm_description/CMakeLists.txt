cmake_minimum_required(VERSION 3.16)
project(rebotarm_description NONE)
find_package(ament_cmake REQUIRED)

# Source viewers use relative meshes. ROS package URIs are generated only at install time.
get_filename_component(root "${CMAKE_CURRENT_SOURCE_DIR}/../../../reBot_Arm_description" ABSOLUTE)
set(arm "${root}/DM")
set(camera "${root}/Camera")
set(urdf "${arm}/urdf/reBot_Arm_DM.urdf")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${urdf}")
file(READ "${urdf}" xml)
string(REPLACE "../meshes/" "package://${PROJECT_NAME}/DM/meshes/" xml "${xml}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/reBot_Arm_DM.urdf" "${xml}")

set(dest "share/${PROJECT_NAME}")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/reBot_Arm_DM.urdf" DESTINATION "${dest}/DM/urdf")
install(DIRECTORY "${arm}/meshes" "${arm}/mjcf" "${arm}/config" "${arm}/licenses" DESTINATION "${dest}/DM")
install(DIRECTORY "${camera}" DESTINATION "${dest}")
ament_package()
