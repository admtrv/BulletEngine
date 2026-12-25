# CMakeLists.txt

cmake_minimum_required(VERSION 3.22)

# c++26 reflection, gcc 16 only
find_program(GCC_16 gcc-16)
find_program(GXX_16 g++-16)

if(NOT GCC_16 OR NOT GXX_16)
    message(FATAL_ERROR "BulletEngine needs gcc 16 for c++26 reflection, install gcc-16 and g++-16")
endif()

set(CMAKE_C_COMPILER "${GCC_16}" CACHE FILEPATH "" FORCE)
set(CMAKE_CXX_COMPILER "${GXX_16}" CACHE FILEPATH "" FORCE)

# as homebrew gcc runtime
if(CMAKE_HOST_APPLE AND NOT CMAKE_OSX_DEPLOYMENT_TARGET)
    execute_process(COMMAND sw_vers -productVersion OUTPUT_VARIABLE MACOS_VERSION OUTPUT_STRIP_TRAILING_WHITESPACE)
    string(REGEX MATCH "^[0-9]+" MACOS_MAJOR "${MACOS_VERSION}")
    set(CMAKE_OSX_DEPLOYMENT_TARGET "${MACOS_MAJOR}.0" CACHE STRING "")
endif()

project(BulletEngine)

if(CMAKE_CXX_COMPILER_VERSION VERSION_LESS 16)
    message(FATAL_ERROR "BulletEngine needs gcc 16 or newer, found ${CMAKE_CXX_COMPILER_VERSION}")
endif()

# address sanitizer
option(SANITIZE "enable AddressSanitizer with extended checks" OFF)

if(SANITIZE)
    message(STATUS "AddressSanitizer enabled")
    set(ASAN_FLAGS "-fsanitize=address -fno-omit-frame-pointer -g")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${ASAN_FLAGS}")
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${ASAN_FLAGS}")

    # embed runtime ASAN options into binary
    add_compile_definitions(ASAN_OPTIONS="detect_leaks=1:strict_string_checks=1:check_initialization_order=1:detect_stack_use_after_return=1:detect_container_overflow=1:abort_on_error=1")
endif()

# connect BulletRender as library
set(BULLET_RENDER_BUILD_APP OFF CACHE BOOL "" FORCE)    # disable building BulletRender as standalone app
add_subdirectory(BulletRender)

# connect BulletPhysics library
add_subdirectory(BulletPhysics)

# lua library
file(GLOB LUA_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/external/lua/*.c)
list(REMOVE_ITEM LUA_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/external/lua/lua.c          # standalone interpreter
    ${CMAKE_CURRENT_SOURCE_DIR}/external/lua/onelua.c)      # every source in one file

add_library(lua STATIC ${LUA_SOURCES})
target_include_directories(lua PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/external/lua)

if(APPLE)
    target_compile_definitions(lua PUBLIC LUA_USE_MACOSX)
else()
    target_compile_definitions(lua PUBLIC LUA_USE_LINUX)
endif()

# core
file(GLOB_RECURSE CORE_SOURCES CONFIGURE_DEPENDS "${CMAKE_SOURCE_DIR}/src/*.cpp")

file(GLOB_RECURSE EDITOR_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/src/interface/*.cpp"
    "${CMAKE_SOURCE_DIR}/src/build/*.cpp")
list(REMOVE_ITEM CORE_SOURCES ${EDITOR_SOURCES})

set(LIB_NAME ${PROJECT_NAME}Lib)

add_library(${LIB_NAME} STATIC ${CORE_SOURCES})
target_include_directories(${LIB_NAME} PUBLIC ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/external/sol2/include)
target_link_libraries(${LIB_NAME} PUBLIC BulletRenderLib BulletPhysicsLib lua)

set_target_properties(${LIB_NAME} PROPERTIES OUTPUT_NAME ${PROJECT_NAME})

# c++26 reflection
target_compile_features(${LIB_NAME} PUBLIC cxx_std_26)
target_compile_options(${LIB_NAME} PUBLIC -freflection)

# no gcc 16 runtime on user machine, sanitizer brings shared one
if(NOT SANITIZE)
    target_link_options(${LIB_NAME} PUBLIC -static-libstdc++ -static-libgcc)
endif()

# editor
add_executable(${PROJECT_NAME} ${CMAKE_SOURCE_DIR}/main.cpp ${EDITOR_SOURCES})
target_link_libraries(${PROJECT_NAME} PRIVATE ${LIB_NAME} BulletRenderInterfaceLib)

set(PLATFORM ${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR})

if(APPLE)
    set(PLATFORM macOS-${CMAKE_SYSTEM_PROCESSOR})
endif()

target_compile_definitions(${PROJECT_NAME} PRIVATE HOST_PLATFORM="${PLATFORM}")

# game executable
set(RUNTIME_NAME ${PROJECT_NAME}Runtime)
add_executable(${RUNTIME_NAME} ${CMAKE_SOURCE_DIR}/main_runtime.cpp)
target_link_libraries(${RUNTIME_NAME} PRIVATE ${LIB_NAME})

install(TARGETS ${RUNTIME_NAME} RUNTIME DESTINATION . COMPONENT Template)

# templates, one per configuration
include(ExternalProject)
add_custom_target(${PROJECT_NAME}Templates)

if(APPLE)
    set(TEMPLATE_ARGS -DCMAKE_OSX_DEPLOYMENT_TARGET=${CMAKE_OSX_DEPLOYMENT_TARGET})
endif()

foreach(CONFIGURATION Release Debug)
    set(TEMPLATE_NAME ${PROJECT_NAME}Template${CONFIGURATION})

    ExternalProject_Add(${TEMPLATE_NAME}
        EXCLUDE_FROM_ALL ON
        BUILD_ALWAYS ON
        PREFIX ${CMAKE_BINARY_DIR}/templates-build/${CONFIGURATION}
        SOURCE_DIR ${CMAKE_SOURCE_DIR}
        BINARY_DIR ${CMAKE_BINARY_DIR}/templates-build/${CONFIGURATION}/build
        CMAKE_ARGS
            -DCMAKE_BUILD_TYPE=${CONFIGURATION}
            -DCMAKE_MAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}
            ${TEMPLATE_ARGS}
            -DCMAKE_INSTALL_PREFIX=${CMAKE_BINARY_DIR}/templates/${PLATFORM}/${CONFIGURATION}
        BUILD_COMMAND ${CMAKE_COMMAND} --build <BINARY_DIR> --target ${RUNTIME_NAME}
        INSTALL_COMMAND ${CMAKE_COMMAND} --install <BINARY_DIR> --component Template
        USES_TERMINAL_BUILD ON
    )

    add_dependencies(${PROJECT_NAME}Templates ${TEMPLATE_NAME})
endforeach()
