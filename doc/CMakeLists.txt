# Make this cmake dir buildable on its own, e.g. with
# cmake -S doc -B build-doc && cmake --build build-doc --target website
cmake_minimum_required(VERSION 3.12)
project(ompl_doc LANGUAGES NONE)
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../CMakeModules")
include(GNUInstallDirs)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    find_package(Doxygen REQUIRED)
endif()

if(DOXYGEN_FOUND AND NOT CMAKE_VERSION VERSION_LESS 3.9)
    # The website advertises the latest release, i.e., the first
    # "## OMPL <version> (<date>)" heading in the release notes.
    file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/markdown/releaseNotes.md" _ompl_release_headings
        REGEX "^## OMPL ")
    list(GET _ompl_release_headings 0 _ompl_latest_release)
    if(NOT _ompl_latest_release MATCHES "^## OMPL ([0-9]+\\.[0-9]+\\.[0-9]+) \\(([^)]+)\\)$")
        message(FATAL_ERROR "Could not parse the release version and date from the first "
            "\"## OMPL <version> (<date>)\" heading in doc/markdown/releaseNotes.md; "
            "found: \"${_ompl_latest_release}\"")
    endif()
    set(OMPL_RELEASE_VERSION "${CMAKE_MATCH_1}")
    set(OMPL_RELEASE_DATE "${CMAKE_MATCH_2}")
    configure_file("${CMAKE_CURRENT_SOURCE_DIR}/markdown/download.md.in"
        "${CMAKE_BINARY_DIR}/doc/ompl_download.md")
    configure_file("${CMAKE_CURRENT_SOURCE_DIR}/markdown/mainpage.md.in"
        "${CMAKE_BINARY_DIR}/doc/mainpage.md")
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/images/ompl.svg" OMPLSVG)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/images/cforest.svg" CFORESTSVG)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/images/cforest_sampler.svg" CFOREST_SAMPLERSVG)
    configure_file("${CMAKE_CURRENT_SOURCE_DIR}/markdown/api_overview.md.in"
        "${CMAKE_BINARY_DIR}/doc/api_overview.md")
    configure_file("${CMAKE_CURRENT_SOURCE_DIR}/markdown/CForest.md.in"
        "${CMAKE_BINARY_DIR}/doc/CForest.md")

    include(DoxygenSettings)
    set(DOXYGEN_EXCLUDE_PATTERNS "*/deprecated/*")
    doxygen_add_docs(ompl_doc
        "${CMAKE_CURRENT_SOURCE_DIR}/markdown"
        "${CMAKE_CURRENT_SOURCE_DIR}/../demos"
        "${CMAKE_CURRENT_SOURCE_DIR}/../src/ompl"
        "${CMAKE_BINARY_DIR}/doc"
        WORKING_DIRECTORY "${CMAKE_BINARY_DIR}")
    add_custom_command(TARGET ompl_doc POST_BUILD
        COMMAND cp -r images ieee-ram-2012-ompl.pdf "${DOXYGEN_HTML_OUTPUT}"
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")

    # use latexmk to create the OMPL primer PDF
    find_program(LATEXMK latexmk)
    if (LATEXMK)
        add_custom_command(TARGET ompl_doc POST_BUILD
            COMMAND "BIBINPUTS=${CMAKE_CURRENT_SOURCE_DIR}/latex/bib" openout_any=a latexmk -gg -pdf "-outdir=${DOXYGEN_HTML_OUTPUT}" OMPL_Primer.tex
            COMMAND latexmk -c -pdf "-outdir=${DOXYGEN_HTML_OUTPUT}" OMPL_Primer.tex
            WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/latex")
    endif()

    add_custom_target(website
        COMMAND rsync -a ompl_doc/ "$ENV{HOME}/src/ompl.github.io/"
        WORKING_DIRECTORY "${CMAKE_BINARY_DIR}")
    add_dependencies(website ompl_doc)
endif()

# man files should not be installed inside python module
if(NOT SKBUILD)
    install(FILES man/ompl_benchmark_statistics.1
        DESTINATION ${CMAKE_INSTALL_MANDIR}/man1 COMPONENT ompl)
endif()
