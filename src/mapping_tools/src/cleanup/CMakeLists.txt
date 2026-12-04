cmake_minimum_required(VERSION 3.16)
project(cleanup VERSION 0.1.0 LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(CLEANUP_WITH_ROS "Register as a ROS 2 ament package" ON)
if(CLEANUP_WITH_ROS)
    find_package(ament_cmake QUIET)
endif()
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(TBB REQUIRED COMPONENTS tbb)
include(GNUInstallDirs)

add_library(cleanup SHARED src/pipeline.cpp src/visibility.cpp src/io.cpp src/directory.cpp)
add_library(cleanup::cleanup ALIAS cleanup)
target_include_directories(cleanup
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
           $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_include_directories(cleanup SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(cleanup PUBLIC Eigen3::Eigen ${PCL_LIBRARIES} PRIVATE TBB::tbb)
target_compile_options(cleanup PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(cleanup PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION 0)

add_executable(clean_map_bundle src/main.cpp)
target_link_libraries(clean_map_bundle PRIVATE cleanup)
target_compile_options(clean_map_bundle PRIVATE -Wall -Wextra -Wpedantic)
# 保持 ros2 run cleanup clean_map_bundle 的安装约定；普通 CMake 同样使用此路径。
set_target_properties(clean_map_bundle PROPERTIES INSTALL_RPATH "$ORIGIN/..")
install(TARGETS cleanup clean_map_bundle EXPORT cleanupTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES README.md LICENSE NOTICE DESTINATION share/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_executable(cleanup_test test/cleanup_test.cpp)
    target_include_directories(cleanup_test PRIVATE src)
    target_link_libraries(cleanup_test PRIVATE cleanup GTest::gtest_main)
    add_test(NAME cleanup_geometry COMMAND cleanup_test)
    add_test(NAME cleanup_cli COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/test_cli.py $<TARGET_FILE:clean_map_bundle>)
endif()

if(CLEANUP_WITH_ROS AND ament_cmake_FOUND)
    ament_export_targets(cleanupTargets HAS_LIBRARY_TARGET)
    ament_export_dependencies(Eigen3 PCL)
    ament_package()
else()
    include(CMakePackageConfigHelpers)
    configure_package_config_file(cmake/cleanupConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/cleanupConfig.cmake
        INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/cleanup)
    write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/cleanupConfigVersion.cmake
        VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
    install(EXPORT cleanupTargets NAMESPACE cleanup:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/cleanup)
    install(FILES ${CMAKE_CURRENT_BINARY_DIR}/cleanupConfig.cmake
                  ${CMAKE_CURRENT_BINARY_DIR}/cleanupConfigVersion.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/cleanup)
endif()
