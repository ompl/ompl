macro(add_ompl_test test_name)
  add_executable(${ARGV})
  target_link_libraries(${test_name}
    ompl::ompl
    Boost::program_options
    Boost::serialization
    Boost::unit_test_framework)
  add_test(NAME ${test_name} COMMAND $<TARGET_FILE:${test_name}>)
endmacro(add_ompl_test)

macro(add_ompl_python_test test_file)
  get_filename_component(test_name "${test_file}" NAME)
  add_test(${test_name} "${Python_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/${test_file}" "-v")
endmacro(add_ompl_python_test)

# Helper function for target_link_flags() below. Appends the link flags and
# pkg-config dependencies needed for a single link item to the variables
# _link_flags and _pkg_deps of the calling scope. Imported targets (e.g.,
# Boost::serialization) are resolved to the libraries they refer to, including
# their INTERFACE_LINK_LIBRARIES. The generator expressions used for optional
# dependencies, $<$<BOOL:cond>:item> and $<LINK_ONLY:item>, are unwrapped; any
# other generator expression is skipped, since it cannot be evaluated here.
function(_ompl_link_item_flags _lib _nested)
    while(_lib MATCHES "^\\$<")
        if(_lib MATCHES "^\\$<\\$<BOOL:([^>]*)>:(.+)>$")
            string(TOUPPER "${CMAKE_MATCH_1}" _cond)
            set(_lib "${CMAKE_MATCH_2}")
            if(_cond STREQUAL "" OR _cond MATCHES "^(0|OFF|NO|FALSE|N|IGNORE|NOTFOUND)$" OR _cond MATCHES "-NOTFOUND$")
                return()
            endif()
        elseif(_lib MATCHES "^\\$<LINK_ONLY:(.+)>$")
            set(_lib "${CMAKE_MATCH_1}")
        else()
            return()
        endif()
    endwhile()
    if(_lib MATCHES "[<>]")
        # fragment of a generator expression that was split at a ";"
        return()
    endif()

    if(TARGET ${_lib})
        # the spot and bddx libraries can be pulled in via a dependency on libspot.pc
        if(_lib STREQUAL "Spot::Spot")
            list(APPEND _pkg_deps "libspot")
            set(_pkg_deps "${_pkg_deps}" PARENT_SCOPE)
            return()
        endif()
        get_target_property(_aliased ${_lib} ALIASED_TARGET)
        if(_aliased)
            set(_lib ${_aliased})
        endif()
        list(FIND _visited_targets ${_lib} _index)
        get_target_property(_imported ${_lib} IMPORTED)
        if(NOT _index EQUAL -1 OR NOT _imported)
            # already processed, or one of the targets built by this project
            return()
        endif()
        list(APPEND _visited_targets ${_lib})
        get_target_property(_type ${_lib} TYPE)
        if(_type STREQUAL "INTERFACE_LIBRARY")
            get_target_property(_libname ${_lib} IMPORTED_LIBNAME)
            if(_libname)
                list(APPEND _link_flags "-l${_libname}")
            endif()
        else()
            # prefer the location for the current build type
            string(TOUPPER "${CMAKE_BUILD_TYPE}" _build_type)
            set(_props "")
            if(_build_type)
                list(APPEND _props "IMPORTED_LOCATION_${_build_type}")
            endif()
            list(APPEND _props IMPORTED_LOCATION)
            get_target_property(_configs ${_lib} IMPORTED_CONFIGURATIONS)
            if(_configs)
                foreach(_config ${_configs})
                    string(TOUPPER "${_config}" _config)
                    list(APPEND _props "IMPORTED_LOCATION_${_config}")
                endforeach()
            endif()
            set(_location "")
            foreach(_prop ${_props})
                if(NOT _location)
                    get_target_property(_location ${_lib} ${_prop})
                endif()
            endforeach()
            if(_location)
                _ompl_link_item_flags("${_location}" TRUE)
            endif()
        endif()
        get_target_property(_deps ${_lib} INTERFACE_LINK_LIBRARIES)
        if(_deps)
            foreach(_dep ${_deps})
                _ompl_link_item_flags("${_dep}" TRUE)
            endforeach()
        endif()
    elseif(_lib MATCHES "^-")
        # linker flags such as -lfoo or -pthread
        list(APPEND _link_flags "${_lib}")
    else()
        get_filename_component(_dir "${_lib}" DIRECTORY)
        get_filename_component(_basename "${_lib}" NAME_WE)
        get_filename_component(_ext "${_lib}" EXT)
        get_filename_component(_name "${_lib}" NAME)
        if(_name MATCHES "^(.+)\\.(so(\\.[0-9]+)*|a|dylib|tbd)$")
            # shared or static library, possibly versioned (e.g., libfoo.so.1.2.3);
            # the name itself may contain dots (e.g., libglib-2.0.so)
            set(_basename "${CMAKE_MATCH_1}")
            if(_dir)
                list(FIND CMAKE_CXX_IMPLICIT_LINK_DIRECTORIES "${_dir}" _index)
                if(_index EQUAL -1)
                    list(APPEND _link_flags "-L${_dir}")
                endif()
            endif()
            string(REGEX REPLACE "^${CMAKE_SHARED_LIBRARY_PREFIX}" "" _libname "${_basename}")
            list(APPEND _link_flags "-l${_libname}")
        elseif(_ext STREQUAL ".framework")
            # macOS frameworks, which are also dynamic libraries
            list(APPEND _link_flags "-framework ${_basename}")
        elseif(_dir)
            # any other file (e.g., an object file or a library without a
            # recognized suffix) is passed to the linker as is
            list(APPEND _link_flags "${_lib}")
        elseif(_nested AND NOT _lib MATCHES "::")
            # plain library names listed by imported targets, e.g., "dl"
            list(APPEND _link_flags "-l${_lib}")
        elseif(NOT _lib MATCHES "::")
            # libraries found by pkg-config are just returned as "foo",
            # not "libfoo.so".
            list(FIND _targets ${_lib} _index)
            if(_index EQUAL -1)
                # the spot and bddx libraries can be pulled in via a dependency on libspot.pc
                if(_lib STREQUAL spot)
                    list(APPEND _pkg_deps "libspot")
                elseif(NOT (_lib STREQUAL "bddx" OR _lib STREQUAL "m"))
                    list(APPEND _pkg_deps "${_lib}")
                endif()
            endif()
        endif()
    endif()
    set(_link_flags "${_link_flags}" PARENT_SCOPE)
    set(_pkg_deps "${_pkg_deps}" PARENT_SCOPE)
    set(_visited_targets "${_visited_targets}" PARENT_SCOPE)
endfunction()

# Computes the link flags and package dependencies for a list of targets. This command:
#
#   target_link_flags(target1 target2 ...)
#
# sets the following variables in the calling context:
#
#   target1_LINK_FLAGS
#   target1_PKG_DEPS
#
# Note that the link flags for *all* targets are combined into two variables.
# The second variable is used for libraries that were found with pkg-config.
# CMake imported targets are converted into link flags; they are never listed
# as pkg-config dependencies.
# This function is intended for generating pkg-config *.pc files.
function(target_link_flags)
    set(_link_flags "")
    set(_pkg_deps "")
    set(_visited_targets "")
    set(_targets ${ARGV})
    foreach(_target ${ARGV})
        get_target_property(_link_dirs ${_target} LINK_DIRECTORIES)
        foreach(_dir ${_link_dirs})
            if(NOT ("${_dir}" STREQUAL "_link_dirs-NOTFOUND"))
                list(APPEND _link_flags "-L${_dir}")
            endif()
        endforeach()
        set(_link_dirs "${_link_dirs};${_link_dirs_target}")
        get_target_property(_link_libs ${_target} LINK_LIBRARIES)
        if(_link_libs)
            foreach(_lib ${_link_libs})
                _ompl_link_item_flags("${_lib}" FALSE)
            endforeach()
        endif()
    endforeach()
    # drop repeated flags, but keep every -Wl,... item, since those come in
    # pairs such as -Wl,-whole-archive ... -Wl,-no-whole-archive
    set(_seen_flags "")
    foreach(_flag ${_link_flags})
        list(FIND _seen_flags "${_flag}" _index)
        if(_index EQUAL -1 OR _flag MATCHES "^-Wl,")
            list(APPEND _seen_flags "${_flag}")
            set(_link_flags_str "${_link_flags_str} ${_flag}")
        endif()
    endforeach()
    string(STRIP "${_link_flags_str}" _link_flags_str)
    set(${ARGV0}_LINK_FLAGS "${_link_flags_str}" PARENT_SCOPE)

    list(REMOVE_DUPLICATES _pkg_deps)
    foreach(_dep ${_pkg_deps})
        set(_pkg_dep_str "${_pkg_dep_str} ${_dep}")
    endforeach()
    string(STRIP "${_pkg_dep_str}" _pkg_dep_str)
    set(${ARGV0}_PKG_DEPS "${_pkg_dep_str}" PARENT_SCOPE)
endfunction()

option(OMPL_VERSIONED_INSTALL "Install header files in include/ompl-X.Y/ompl, where X and Y are the major and minor version numbers" ON)
add_feature_info(OMPL_VERSIONED_INSTALL "${OMPL_VERSIONED_INSTALL}" "Whether to install header files in\n   <prefix>/include/ompl-X.Y/ompl, where X and Y are the major and minor\n   version numbers.")
if (OMPL_VERSIONED_INSTALL)
    set(CMAKE_INSTALL_INCLUDEDIR "include/ompl-${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}")
    # GNUInstallDirs has already computed the absolute path from the old value;
    # it is used for the includedir in ompl.pc
    set(CMAKE_INSTALL_FULL_INCLUDEDIR "${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_INCLUDEDIR}")
endif()

find_program(DOCKER docker NO_CMAKE_SYSTEM_PATH)
find_path(DOCKERFILE_PATH ompl.Dockerfile
    PATHS "${CMAKE_SOURCE_DIR}/scripts/docker" "${CMAKE_SOURCE_DIR}/ompl/scripts/docker"
    NO_DEFAULT_PATH)
if (DOCKER AND UNIX)
    add_custom_target(docker)
    macro(add_docker_target name)
        if(${ARGC} GREATER 1)
            get_filename_component(_path "${ARGV1}" ABSOLUTE)
        else()
            set(_path "${CMAKE_CURRENT_SOURCE_DIR}")
        endif()
        add_custom_target(docker-${name}
            COMMAND ${DOCKER} build -t "${name}:${PROJECT_VERSION}" -f ${DOCKERFILE_PATH}/${name}.Dockerfile "${_path}")
        add_dependencies(docker docker-${name})
    endmacro()
else()
    macro(add_docker_target name)
        # do nothing
    endmacro()
endif()
