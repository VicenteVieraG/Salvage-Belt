find_package(Doxygen)

if(DOXYGEN_FOUND)
    add_custom_target(docs
        COMMAND "${DOXYGEN_EXECUTABLE}"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different benchmarks/simulation.csv benchmarks/replay.csv html
        WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}/docs"
        COMMENT "Generating HTML documentation with Doxygen"
        VERBATIM
    )
endif()
