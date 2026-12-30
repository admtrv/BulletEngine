# CMakeLists.txt

cmake_minimum_required(VERSION 3.22)

# gcc 16 only, ide may lack homebrew in path
find_program(GCC_16 NAMES gcc-16 gcc HINTS /opt/homebrew/bin)
find_program(GXX_16 NAMES g++-16 g++ HINTS /opt/homebrew/bin)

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

if(NOT CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_VERSION VERSION_LESS 16)
    message(FATAL_ERROR "BulletEngine needs gcc 16 or newer, found ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
endif()

# no optimization otherwise
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

include(BulletRender/cmake/Sanitize.cmake)
include(BulletRender/cmake/Embed.cmake)
include(cmake/Templates.cmake)
include(cmake/Bundle.cmake)

# modules
add_subdirectory(BulletRender)
add_subdirectory(BulletPhysics)
add_subdirectory(external)

# sources
file(GLOB_RECURSE CORE_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")

file(GLOB_RECURSE EDITOR_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/interface/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/build/*.cpp")

list(REMOVE_ITEM CORE_SOURCES ${EDITOR_SOURCES})

# embedded logo
set(ICON_CPP ${CMAKE_CURRENT_BINARY_DIR}/generated/Icon.cpp)
embed(${ICON_CPP} "${CMAKE_CURRENT_SOURCE_DIR}/resources/Icon.png" project/Icon.h BulletEngine::project::builtinIcon)

# core
set(LIB_NAME ${PROJECT_NAME}Lib)
add_library(${LIB_NAME} STATIC ${CORE_SOURCES} ${ICON_CPP})
target_include_directories(${LIB_NAME} PUBLIC src)
target_link_libraries(${LIB_NAME} PUBLIC BulletRenderLib BulletPhysicsLib sol2 miniaudio)
set_target_properties(${LIB_NAME} PROPERTIES OUTPUT_NAME ${PROJECT_NAME})

# c++26 reflection
target_compile_features(${LIB_NAME} PUBLIC cxx_std_26)
target_compile_options(${LIB_NAME} PUBLIC -freflection)

# wrong type from script raises error
target_compile_definitions(${LIB_NAME} PUBLIC SOL_ALL_SAFETIES_ON=1 SOL_PRINT_ERRORS=0)

# no gcc 16 runtime on user machine
if(NOT SANITIZE)
    target_link_options(${LIB_NAME} PUBLIC "$<IF:$<PLATFORM_ID:Windows>,-static,-static-libstdc++;-static-libgcc>")
endif()

# mingw libstdc++ has second copy of inline exceptions
if(MINGW)
    target_link_options(${LIB_NAME} PUBLIC $<$<CONFIG:Debug>:-Wl,--allow-multiple-definition>)
endif()

# templates and exported games
if(APPLE)
    set(PLATFORM macOS-${CMAKE_SYSTEM_PROCESSOR})
elseif(WIN32)
    set(PLATFORM Windows-x86_64)
else()
    set(PLATFORM ${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR})
endif()

# editor
add_executable(${PROJECT_NAME} main.cpp ${EDITOR_SOURCES})
target_link_libraries(${PROJECT_NAME} PRIVATE ${LIB_NAME} BulletRenderInterfaceLib)
target_compile_definitions(${PROJECT_NAME} PRIVATE HOST_PLATFORM="${PLATFORM}")

if(APPLE)
    # reconfigure once version changes
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/Version.h)
    file(READ src/Version.h VERSION_TEXT)
    string(REGEX MATCH "[0-9]+\\.[0-9]+\\.[0-9]+" VERSION "${VERSION_TEXT}")

    make_bundle(${PROJECT_NAME} ${CMAKE_CURRENT_SOURCE_DIR}/resources/Icon.png com.bulletengine.editor ${VERSION})
endif()

# game
set(RUNTIME_NAME ${PROJECT_NAME}Runtime)
add_executable(${RUNTIME_NAME} main_runtime.cpp)
target_link_libraries(${RUNTIME_NAME} PRIVATE ${LIB_NAME})

if(WIN32)
    target_sources(${PROJECT_NAME} PRIVATE resources/Windows/Manifest.rc)
    target_sources(${RUNTIME_NAME} PRIVATE resources/Windows/Manifest.rc)

    # console in debug only
    set_target_properties(${PROJECT_NAME} ${RUNTIME_NAME} PROPERTIES WIN32_EXECUTABLE "$<NOT:$<CONFIG:Debug>>")
endif()

add_templates(${PROJECT_NAME}Templates ${RUNTIME_NAME} ${PLATFORM})
