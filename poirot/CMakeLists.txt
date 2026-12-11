cmake_minimum_required(VERSION 3.10)
project(poirot)

# Set C++ standard to 17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(poirot_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(CURL REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/poirot.cpp
  src/utils/sysfs_reader.cpp
  src/utils/thread_metrics.cpp
  src/utils/rapl_monitor.cpp
  src/utils/gpu_monitor.cpp
  src/utils/nvml_loader.cpp
  src/utils/co2_manager.cpp
  src/utils/system_info_reader.cpp
  src/utils/string_utils.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${CURL_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME}
  CURL::libcurl
  rclcpp::rclcpp
  ${poirot_msgs_TARGETS}
  ament_index_cpp::ament_index_cpp
  ${CMAKE_DL_LIBS}
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(rclcpp poirot_msgs CURL ament_index_cpp)

install(DIRECTORY include/
  DESTINATION include/
)

# Install library
install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install data files
install(FILES data/iso_country_codes.csv
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(${PROJECT_NAME})

# Install Python package
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rapl_monitor test/test_rapl_monitor.cpp)
  target_link_libraries(test_rapl_monitor ${PROJECT_NAME})
  ament_add_gtest(test_thread_metrics test/test_thread_metrics.cpp)
  target_link_libraries(test_thread_metrics ${PROJECT_NAME})
  ament_add_gtest(test_child_profiling test/test_child_profiling.cpp)
  target_link_libraries(test_child_profiling ${PROJECT_NAME})
  ament_add_gtest(test_gpu_monitor test/test_gpu_monitor.cpp)
  target_link_libraries(test_gpu_monitor ${PROJECT_NAME})
  ament_add_gtest(test_energy_quality test/test_energy_quality.cpp)
  target_link_libraries(test_energy_quality ${PROJECT_NAME})
  ament_add_gtest(test_singleton test/test_singleton.cpp)
  target_link_libraries(test_singleton ${PROJECT_NAME})
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_child_profiling_py test/test_child_profiling.py)
  ament_add_pytest_test(test_thread_metrics_py test/test_thread_metrics.py)
  ament_add_pytest_test(test_gpu_monitor_py test/test_gpu_monitor.py)
  ament_add_pytest_test(test_rapl_monitor_py test/test_rapl_monitor.py)
  ament_add_pytest_test(test_energy_quality_py test/test_energy_quality.py)
  ament_add_pytest_test(test_singleton_py test/test_singleton.py)
endif()

ament_package()
