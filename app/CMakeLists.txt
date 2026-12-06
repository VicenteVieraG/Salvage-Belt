add_executable(${CMAKE_PROJECT_NAME} main.cpp)
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE salvage::core)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE SALVAGE_BUILD_VISUALIZER=$<BOOL:${SALVAGE_BUILD_VISUALIZER}>)
target_enable_clang_tidy(${CMAKE_PROJECT_NAME})
target_enable_sanitizers(${CMAKE_PROJECT_NAME})

target_include_directories(${CMAKE_PROJECT_NAME}
    PRIVATE ./
    PRIVATE ${CMAKE_BINARY_DIR}/configured_files/includes
)

target_set_warnings(
    ${CMAKE_PROJECT_NAME}
    ${ENABLE_WARNINGS_AS_ERRORS}
)

if(SALVAGE_BUILD_VISUALIZER)
    if(NOT TARGET raylib)
        set(BUILD_EXAMPLES OFF)
        add_subdirectory("${PROJECT_SOURCE_DIR}/external/raylib" "${PROJECT_BINARY_DIR}/external/raylib"
            EXCLUDE_FROM_ALL SYSTEM)
    endif()
    set(visual_dir "${PROJECT_SOURCE_DIR}/src/salvage-belt")
    add_library(salvage-visual-session STATIC "${visual_dir}/Session.cpp")
    target_link_libraries(salvage-visual-session PUBLIC salvage::core)
    target_compile_definitions(salvage-visual-session PRIVATE SALVAGE_ENABLE_THREADS=$<BOOL:${SALVAGE_ENABLE_THREADS}>)
    target_set_warnings(salvage-visual-session ${ENABLE_WARNINGS_AS_ERRORS})
    target_enable_clang_tidy(salvage-visual-session)
    target_enable_sanitizers(salvage-visual-session)

    target_sources(${CMAKE_PROJECT_NAME} PRIVATE "${visual_dir}/Game.cpp" "${visual_dir}/Presentation.cpp"
        "${visual_dir}/RingSky.cpp")
    target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE salvage-visual-session raylib)

    # Keep runs independent of their working directory and refresh edited assets on incremental builds.
    add_custom_target(salvage-assets
        COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different
            "${PROJECT_SOURCE_DIR}/assets" "$<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>/assets"
        VERBATIM
    )
    add_dependencies(${CMAKE_PROJECT_NAME} salvage-assets)
endif()

if(SALVAGE_BUILD_HEADLESS)
    add_executable(salvage-headless headless_main.cpp)
    target_link_libraries(salvage-headless PRIVATE salvage::headless)
    target_set_warnings(salvage-headless ${ENABLE_WARNINGS_AS_ERRORS})
    target_enable_clang_tidy(salvage-headless)
    target_enable_sanitizers(salvage-headless)
endif()

if(SALVAGE_BUILD_ANALYTICS)
    add_executable(salvage-analytics analytics_main.cpp)
    target_link_libraries(salvage-analytics PRIVATE salvage::analytics)
    target_include_directories(salvage-analytics PRIVATE "${CMAKE_BINARY_DIR}/configured_files/includes")
    target_set_warnings(salvage-analytics ${ENABLE_WARNINGS_AS_ERRORS})
    target_enable_clang_tidy(salvage-analytics)
    target_enable_sanitizers(salvage-analytics)
endif()
