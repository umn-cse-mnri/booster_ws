cmake_minimum_required(VERSION 3.8)
project(k1_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config launch
  DESTINATION share/${PROJECT_NAME}/
)

foreach(optional_dir meshes assets)
  if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/${optional_dir}")
    install(DIRECTORY "${optional_dir}"
      DESTINATION share/${PROJECT_NAME}/
    )
  endif()
endforeach()

install(PROGRAMS scripts/generate_k1_urdf.py
  DESTINATION share/${PROJECT_NAME}/scripts
)

ament_package()
