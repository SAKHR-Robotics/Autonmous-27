cmake_minimum_required(VERSION 3.8)
project(worlds)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Install world files
install(DIRECTORY worlds
  DESTINATION share/${PROJECT_NAME}
)

# Install data and models directories
install(DIRECTORY data models
  DESTINATION share/${PROJECT_NAME}
)

# Install interactive world selector script
install(PROGRAMS launch_world.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
