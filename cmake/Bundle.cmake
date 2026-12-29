# Bundle.cmake

# executable -> macos app
function(make_bundle TARGET PICTURE IDENTIFIER VERSION)
    set(ICONSET ${CMAKE_CURRENT_BINARY_DIR}/generated/${TARGET}.iconset)
    set(ICON ${CMAKE_CURRENT_BINARY_DIR}/generated/${TARGET}.icns)

    # names fixed by iconutil
    foreach(SIZE 16 32 128 256 512)
        math(EXPR DOUBLE "${SIZE} * 2")

        list(APPEND RESIZE
            COMMAND sips -z ${SIZE} ${SIZE} ${PICTURE} --out ${ICONSET}/icon_${SIZE}x${SIZE}.png > /dev/null
            COMMAND sips -z ${DOUBLE} ${DOUBLE} ${PICTURE} --out ${ICONSET}/icon_${SIZE}x${SIZE}@2x.png > /dev/null)
    endforeach()

    add_custom_command(
        OUTPUT ${ICON}
        COMMAND ${CMAKE_COMMAND} -E make_directory ${ICONSET}
        ${RESIZE}
        COMMAND iconutil -c icns ${ICONSET} -o ${ICON}
        DEPENDS ${PICTURE}
        COMMENT "Packing ${TARGET}.icns"
        VERBATIM
    )

    target_sources(${TARGET} PRIVATE ${ICON})
    set_source_files_properties(${ICON} PROPERTIES MACOSX_PACKAGE_LOCATION Resources)

    set_target_properties(${TARGET} PROPERTIES
        MACOSX_BUNDLE ON
        MACOSX_BUNDLE_INFO_PLIST ${CMAKE_CURRENT_SOURCE_DIR}/resources/macOS/Info.plist.in
        MACOSX_BUNDLE_BUNDLE_NAME ${TARGET}
        MACOSX_BUNDLE_GUI_IDENTIFIER ${IDENTIFIER}
        MACOSX_BUNDLE_ICON_FILE ${TARGET}.icns
        MACOSX_BUNDLE_BUNDLE_VERSION ${VERSION}
    )
endfunction()
