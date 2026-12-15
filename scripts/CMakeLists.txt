if(NOT SKBUILD)
    install(PROGRAMS ompl_benchmark_statistics.py
        DESTINATION ${CMAKE_INSTALL_BINDIR}
        COMPONENT ompl)
    install(FILES "${CMAKE_SOURCE_DIR}/doc/man/ompl_benchmark_statistics.1"
        DESTINATION ${CMAKE_INSTALL_MANDIR}/man1 COMPONENT ompl)
endif()
