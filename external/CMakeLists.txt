# CMakeLists.txt

# lua
file(GLOB LUA_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/lua/*.c)
list(REMOVE_ITEM LUA_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/lua/lua.c          # standalone interpreter
    ${CMAKE_CURRENT_SOURCE_DIR}/lua/onelua.c)      # every source in one file

add_library(lua STATIC ${LUA_SOURCES})
target_include_directories(lua PUBLIC lua)
target_compile_definitions(lua PUBLIC
    $<$<PLATFORM_ID:Darwin>:LUA_USE_MACOSX>
    $<$<PLATFORM_ID:Linux>:LUA_USE_LINUX>)

# sol2
add_library(sol2 INTERFACE)
target_include_directories(sol2 INTERFACE sol2/include)
target_link_libraries(sol2 INTERFACE lua)

# miniaudio
find_package(Threads REQUIRED)

add_library(miniaudio STATIC miniaudio/miniaudio.c)
target_include_directories(miniaudio PUBLIC miniaudio)
target_compile_definitions(miniaudio PUBLIC MA_NO_RESOURCE_MANAGER MA_NO_ENCODING MA_NO_GENERATION)
target_link_libraries(miniaudio PUBLIC Threads::Threads ${CMAKE_DL_LIBS} $<$<PLATFORM_ID:Linux>:m>)

# gcc fails on coreaudio headers
if(APPLE)
    set(CMAKE_OBJC_COMPILER /usr/bin/clang CACHE FILEPATH "")
    enable_language(OBJC)
    set_source_files_properties(miniaudio/miniaudio.c PROPERTIES LANGUAGE OBJC)
endif()
