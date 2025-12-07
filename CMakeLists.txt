cmake_minimum_required(VERSION 3.15)
project(urdf_collision_detector_demo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 注意：使用 GDB 调试时，需要使用 Debug 模式编译
# 编译命令: cmake -DCMAKE_BUILD_TYPE=Debug ..
# 或者: cmake -DCMAKE_BUILD_TYPE=RelWithDebInfo ..  (包含调试信息但优化)

# Find URDF_Parser
set(URDF_PARSER_ROOT_HINT $ENV{URDF_PARSER_ROOT})

if(URDF_PARSER_ROOT_HINT)
  set(_URDF_PARSER_HINTS
      HINTS
        "${URDF_PARSER_ROOT_HINT}"
        "${URDF_PARSER_ROOT_HINT}/build")
else()
  set(_URDF_PARSER_HINTS)
endif()

find_path(URDF_PARSER_INCLUDE_DIR
          NAMES urdf/model.h
          ${_URDF_PARSER_HINTS}
          PATH_SUFFIXES include)

find_library(URDF_PARSER_LIBRARY
             NAMES urdfparser
             ${_URDF_PARSER_HINTS})

if(NOT URDF_PARSER_INCLUDE_DIR OR NOT URDF_PARSER_LIBRARY)
  message(FATAL_ERROR "未找到 ORB-HD/URDF_Parser 库，请通过 URDF_PARSER_ROOT 或安装路径提供。")
endif()

# Find RBDL
set(RBDL_ROOT_HINT $ENV{RBDL_ROOT})

if(RBDL_ROOT_HINT)
  set(_RBDL_HINTS
      HINTS
        "${RBDL_ROOT_HINT}"
        "${RBDL_ROOT_HINT}/rbdl-build"
        "${RBDL_ROOT_HINT}/build")
else()
  set(_RBDL_HINTS)
endif()

find_path(RBDL_INCLUDE_DIR
          NAMES rbdl/rbdl.h
          ${_RBDL_HINTS}
          PATH_SUFFIXES include
          HINTS
          $ENV{RBDL_PATH}/include
          /usr/local/include
          /usr/include)

find_library(RBDL_LIBRARY
             NAMES rbdl
             ${_RBDL_HINTS}
             PATH_SUFFIXES lib
             HINTS
             $ENV{RBDL_PATH}/lib
             /usr/local/lib
             /usr/lib)

if(NOT RBDL_INCLUDE_DIR OR NOT RBDL_LIBRARY)
  message(FATAL_ERROR "未找到 RBDL 库，请通过 RBDL_ROOT 或安装路径提供。")
endif()

# Find Eigen3 (RBDL dependency)
find_package(Eigen3 3.0.0 QUIET)

if(Eigen3_FOUND)
  message(STATUS "找到 Eigen3 (通过 find_package): ${EIGEN3_INCLUDE_DIR}")
else()
  find_path(EIGEN3_INCLUDE_DIR
            NAMES Eigen/Dense
            HINTS
            /usr/include/eigen3
            /usr/local/include/eigen3
            /usr/include
            /usr/local/include
            $ENV{EIGEN3_ROOT}/include
            PATH_SUFFIXES eigen3 eigen)
  
  if(EIGEN3_INCLUDE_DIR)
    set(Eigen3_FOUND TRUE)
    message(STATUS "找到 Eigen3 (手动查找): ${EIGEN3_INCLUDE_DIR}")
  else()
    message(FATAL_ERROR "未找到 Eigen3 库")
  endif()
endif()

# Find FCL
set(FCL_ROOT_HINT $ENV{FCL_ROOT})

if(FCL_ROOT_HINT)
  set(_FCL_HINTS
      HINTS
        "${FCL_ROOT_HINT}"
        "${FCL_ROOT_HINT}/build")
else()
  set(_FCL_HINTS)
endif()

# Try to find FCL using pkg-config first
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(FCL_PKG QUIET fcl)
  if(FCL_PKG_FOUND)
    message(STATUS "找到 FCL (通过 pkg-config): ${FCL_PKG_VERSION}")
    list(JOIN FCL_PKG_INCLUDE_DIRS ";" FCL_INCLUDE_DIR_STR)
    set(FCL_INCLUDE_DIR ${FCL_PKG_INCLUDE_DIRS})
    set(FCL_LIBRARY ${FCL_PKG_LIBRARIES})
    set(FCL_LIBRARY_DIRS ${FCL_PKG_LIBRARY_DIRS})
  endif()
endif()

# If pkg-config didn't work, try find_package
if(NOT FCL_PKG_FOUND)
  find_package(fcl QUIET)
  
  if(fcl_FOUND)
    message(STATUS "找到 FCL (通过 find_package)")
    set(FCL_INCLUDE_DIR ${fcl_INCLUDE_DIRS})
    set(FCL_LIBRARY ${fcl_LIBRARIES})
  else()
    # Manual search
    find_path(FCL_INCLUDE_DIR
              NAMES fcl/fcl.h
              ${_FCL_HINTS}
              PATH_SUFFIXES include
              HINTS
              /usr/local/include
              /usr/include)

    find_library(FCL_LIBRARY
                 NAMES fcl
                 ${_FCL_HINTS}
                 PATH_SUFFIXES lib
                 HINTS
                 /usr/local/lib
                 /usr/lib
                 /usr/lib/x86_64-linux-gnu)
  endif()
endif()

if(NOT FCL_INCLUDE_DIR OR NOT FCL_LIBRARY)
  message(FATAL_ERROR "未找到 FCL 库，请通过 FCL_ROOT 环境变量指定路径，或确保 FCL 已安装到系统路径")
endif()

message(STATUS "FCL Include: ${FCL_INCLUDE_DIR}")
message(STATUS "FCL Library: ${FCL_LIBRARY}")

# Optional: Find OpenGL and GLUT for visualization
find_package(OpenGL QUIET)

if(OpenGL_FOUND)
  # Try to find GLUT
  find_library(GLUT_LIBRARY
               NAMES glut GLUT
               HINTS
               /usr/lib
               /usr/local/lib
               /usr/lib/x86_64-linux-gnu)
  
  find_path(GLUT_INCLUDE_DIR
           NAMES GL/glut.h
           HINTS
           /usr/include
           /usr/local/include)
  
  if(GLUT_LIBRARY AND GLUT_INCLUDE_DIR)
    message(STATUS "找到 OpenGL 和 GLUT，将启用可视化功能")
    set(ENABLE_VISUALIZATION ON)
  else()
    message(STATUS "找到 OpenGL 但未找到 GLUT，将禁用可视化功能")
    message(STATUS "  安装命令: sudo apt-get install freeglut3-dev")
    set(ENABLE_VISUALIZATION OFF)
  endif()
else()
  message(STATUS "未找到 OpenGL，将禁用可视化功能")
  message(STATUS "  安装命令: sudo apt-get install libgl1-mesa-dev freeglut3-dev")
  set(ENABLE_VISUALIZATION OFF)
endif()

# Add executable
add_executable(self_collision_check examples/self_collision_check.cpp)

target_include_directories(self_collision_check PRIVATE 
  ${URDF_PARSER_INCLUDE_DIR}
  ${RBDL_INCLUDE_DIR}
  ${FCL_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIR})

# 收集所有需要的库
set(TARGET_LIBS
  ${URDF_PARSER_LIBRARY}
  ${RBDL_LIBRARY}
)

if(FCL_PKG_FOUND)
  list(APPEND TARGET_LIBS ${FCL_PKG_LIBRARIES})
  target_link_directories(self_collision_check PRIVATE ${FCL_PKG_LIBRARY_DIRS})
else()
  list(APPEND TARGET_LIBS ${FCL_LIBRARY})
endif()

if(ENABLE_VISUALIZATION)
  target_include_directories(self_collision_check PRIVATE ${GLUT_INCLUDE_DIR})
  # Find and link GLU library (needed for gluLookAt, gluPerspective)
  find_library(GLU_LIBRARY
               NAMES GLU glu
               HINTS
               /usr/lib
               /usr/local/lib
               /usr/lib/x86_64-linux-gnu)
  
  if(GLU_LIBRARY)
    message(STATUS "找到 GLU 库: ${GLU_LIBRARY}")
    list(APPEND TARGET_LIBS ${GLU_LIBRARY})
  else()
    message(WARNING "未找到 GLU 库，某些可视化功能可能不可用")
  endif()
  
  list(APPEND TARGET_LIBS OpenGL::GL ${GLUT_LIBRARY})
  target_compile_definitions(self_collision_check PRIVATE ENABLE_VISUALIZATION)
endif()

target_link_libraries(self_collision_check PRIVATE ${TARGET_LIBS})

# Add executable for self collision and environment collision check
add_executable(self_collision_and_env_collision_check examples/self_collision_and_env_collision_check.cpp)

target_include_directories(self_collision_and_env_collision_check PRIVATE 
  ${URDF_PARSER_INCLUDE_DIR}
  ${RBDL_INCLUDE_DIR}
  ${FCL_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIR})

# 收集所有需要的库（与self_collision_check相同）
set(TARGET_LIBS_ENV
  ${URDF_PARSER_LIBRARY}
  ${RBDL_LIBRARY}
)

if(FCL_PKG_FOUND)
  list(APPEND TARGET_LIBS_ENV ${FCL_PKG_LIBRARIES})
  target_link_directories(self_collision_and_env_collision_check PRIVATE ${FCL_PKG_LIBRARY_DIRS})
else()
  list(APPEND TARGET_LIBS_ENV ${FCL_LIBRARY})
endif()

if(ENABLE_VISUALIZATION)
  target_include_directories(self_collision_and_env_collision_check PRIVATE ${GLUT_INCLUDE_DIR})
  # Find and link GLU library (needed for gluLookAt, gluPerspective)
  if(GLU_LIBRARY)
    list(APPEND TARGET_LIBS_ENV ${GLU_LIBRARY})
  endif()
  
  list(APPEND TARGET_LIBS_ENV OpenGL::GL ${GLUT_LIBRARY})
  target_compile_definitions(self_collision_and_env_collision_check PRIVATE ENABLE_VISUALIZATION)
endif()

target_link_libraries(self_collision_and_env_collision_check PRIVATE ${TARGET_LIBS_ENV})

# Add executable for self collision and environment collision check with attach tool
add_executable(self_collision_and_env_collision_check_with_attach_tool examples/self_collision_and_env_collision_check_with_attach_tool.cpp)

target_include_directories(self_collision_and_env_collision_check_with_attach_tool PRIVATE 
  ${URDF_PARSER_INCLUDE_DIR}
  ${RBDL_INCLUDE_DIR}
  ${FCL_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIR})

# 收集所有需要的库（与self_collision_and_env_collision_check相同）
set(TARGET_LIBS_TOOL
  ${URDF_PARSER_LIBRARY}
  ${RBDL_LIBRARY}
)

if(FCL_PKG_FOUND)
  list(APPEND TARGET_LIBS_TOOL ${FCL_PKG_LIBRARIES})
  target_link_directories(self_collision_and_env_collision_check_with_attach_tool PRIVATE ${FCL_PKG_LIBRARY_DIRS})
else()
  list(APPEND TARGET_LIBS_TOOL ${FCL_LIBRARY})
endif()

if(ENABLE_VISUALIZATION)
  target_include_directories(self_collision_and_env_collision_check_with_attach_tool PRIVATE ${GLUT_INCLUDE_DIR})
  # Find and link GLU library (needed for gluLookAt, gluPerspective)
  if(GLU_LIBRARY)
    list(APPEND TARGET_LIBS_TOOL ${GLU_LIBRARY})
  endif()
  
  list(APPEND TARGET_LIBS_TOOL OpenGL::GL ${GLUT_LIBRARY})
  target_compile_definitions(self_collision_and_env_collision_check_with_attach_tool PRIVATE ENABLE_VISUALIZATION)
endif()

target_link_libraries(self_collision_and_env_collision_check_with_attach_tool PRIVATE ${TARGET_LIBS_TOOL})

