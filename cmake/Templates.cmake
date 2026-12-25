# Templates.cmake

# game executable per configuration, exporter copies it
include(ExternalProject)

function(add_templates TARGET RUNTIME PLATFORM)
    install(TARGETS ${RUNTIME} RUNTIME DESTINATION . COMPONENT Template)
    add_custom_target(${TARGET})

    if(APPLE)
        set(PLATFORM_ARGS -DCMAKE_OSX_DEPLOYMENT_TARGET=${CMAKE_OSX_DEPLOYMENT_TARGET})
    endif()

    foreach(CONFIGURATION Release Debug)
        set(NAME ${PROJECT_NAME}Template${CONFIGURATION})
        set(FOLDER ${CMAKE_CURRENT_BINARY_DIR}/templates-build/${CONFIGURATION})

        ExternalProject_Add(${NAME}
            EXCLUDE_FROM_ALL ON
            BUILD_ALWAYS ON
            PREFIX ${FOLDER}
            SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}
            BINARY_DIR ${FOLDER}/build
            CMAKE_ARGS
                -DCMAKE_BUILD_TYPE=${CONFIGURATION}
                -DCMAKE_MAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}
                -DCMAKE_INSTALL_PREFIX=${CMAKE_CURRENT_BINARY_DIR}/templates/${PLATFORM}/${CONFIGURATION}
                ${PLATFORM_ARGS}
            BUILD_COMMAND ${CMAKE_COMMAND} --build <BINARY_DIR> --target ${RUNTIME}
            INSTALL_COMMAND ${CMAKE_COMMAND} --install <BINARY_DIR> --component Template
            USES_TERMINAL_BUILD ON
        )

        add_dependencies(${TARGET} ${NAME})
    endforeach()
endfunction()
