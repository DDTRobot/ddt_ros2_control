cmake_minimum_required(VERSION 3.5)
project(d1_description)
set(INSTALL_DIRS
  mujoco
  urdf
  xacro
)

if($ENV{ROS_VERSION} EQUAL 1)
  # In ROS1 compilation environment
  find_package(catkin REQUIRED COMPONENTS roscpp)

  catkin_package(CATKIN_DEPENDS)

  # Install directories 'meshes' and 'urdf' to the package share directory
  install(DIRECTORY ${INSTALL_DIRS} DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
elseif($ENV{ROS_VERSION} EQUAL 2)
  # In ROS2 compilation environment
  find_package(ament_cmake REQUIRED)
  find_package(d1h_description REQUIRED)

  # Resolve shared meshes and textures for both isolated and merged colcon installations.
  get_filename_component(D1H_MESH_DIR "${d1h_description_DIR}/../meshes" ABSOLUTE)
  file(RELATIVE_PATH D1H_INSTALLED_MESH_DIR
    "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/mujoco" "${D1H_MESH_DIR}")
  get_filename_component(D1H_TEXTURE_DIR "${d1h_description_DIR}/../textures" ABSOLUTE)
  file(RELATIVE_PATH D1H_INSTALLED_TEXTURE_DIR
    "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/mujoco" "${D1H_TEXTURE_DIR}")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/mujoco/robot.xml")
  file(READ "${CMAKE_CURRENT_SOURCE_DIR}/mujoco/robot.xml" D1_MUJOCO_XML)
  string(REPLACE "meshdir=\"../../d1h_description/meshes/\""
    "meshdir=\"${D1H_INSTALLED_MESH_DIR}/\"" D1_MUJOCO_XML "${D1_MUJOCO_XML}")
  string(REPLACE "texturedir=\"../../d1h_description/textures/\""
    "texturedir=\"${D1H_INSTALLED_TEXTURE_DIR}/\"" D1_MUJOCO_XML "${D1_MUJOCO_XML}")
  file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/mujoco")
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/mujoco/robot.xml" "${D1_MUJOCO_XML}")

  list(REMOVE_ITEM INSTALL_DIRS mujoco)
  install(DIRECTORY ${INSTALL_DIRS} DESTINATION share/${PROJECT_NAME})
  install(DIRECTORY mujoco DESTINATION share/${PROJECT_NAME} PATTERN "robot.xml" EXCLUDE)
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/mujoco/robot.xml"
    DESTINATION share/${PROJECT_NAME}/mujoco)

  ament_package()
endif()
