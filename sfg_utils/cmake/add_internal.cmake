macro(sfg_utils__add_internal TARGET_NAME)
    cmake_parse_arguments(
        "ARG"
        "EXECUTABLE"
        ""
        "SOURCES;ADDITIONAL_INCLUDE_DIRS;DEPENDENCIES;ADDITIONAL_INSTALL_TARGETS"
        "${ARGN}"
    )

    include(GNUInstallDirs)

    set(target_name "${TARGET_NAME}")
    set(export_name "${target_name}_targets")

    if(ARG_EXECUTABLE)
        add_executable("${target_name}" "${ARG_SOURCES}")
    else()
        add_library("${target_name}" SHARED "${ARG_SOURCES}")
    endif()

    target_compile_features("${target_name}" PUBLIC c_std_17 cxx_std_20)

    if(ARG_EXECUTABLE)
        target_include_directories("${target_name}" PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        )
    else()
        target_include_directories("${target_name}" PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:include>
        )
    endif()

    set(scope "PUBLIC")
    set(is_system "")

    foreach(include_dir IN LISTS ARG_ADDITIONAL_INCLUDE_DIRS)
        if("${include_dir}" STREQUAL "PUBLIC" OR "${include_dir}" STREQUAL "INTERFACE" OR "${include_dir}" STREQUAL "PRIVATE")
            set(scope "${include_dir}")
            continue()
        endif()

        if("${include_dir}" STREQUAL "SYSTEM")
            set(is_system "SYSTEM")
            continue()
        endif()

        if("${include_dir}" STREQUAL "NO_SYSTEM")
            set(is_system "")
            continue()
        endif()

        if(ARG_EXECUTABLE)
            target_include_directories("${target_name}" ${is_system} "${scope}"
                $<BUILD_INTERFACE:${include_dir}>
            )
        else()
            target_include_directories("${target_name}" ${is_system} "${scope}"
                $<BUILD_INTERFACE:${include_dir}>
                $<INSTALL_INTERFACE:include>
            )
        endif()
    endforeach()

    set(scope "PUBLIC")
    set(export_dependencies "")

    foreach(dependency IN LISTS ARG_DEPENDENCIES)
        if("${dependency}" STREQUAL "PUBLIC" OR "${dependency}" STREQUAL "INTERFACE" OR "${dependency}" STREQUAL "PRIVATE")
            set(scope "${dependency}")
            continue()
        endif()

        target_link_libraries("${target_name}" "${scope}" "${dependency}")

        if(ARG_EXECUTABLE OR "${scope}" STREQUAL "PRIVATE")
            continue()
        endif()

        # Plain libraries, e.g. 'pthread', do not belong to a package.
        if(NOT TARGET "${dependency}")
            continue()
        endif()

        # The package name is the part before '::', or the whole name if there is no namespace.
        string(REGEX REPLACE "::.*$" "" package_name "${dependency}")
        get_target_property(is_imported "${dependency}" IMPORTED)
        get_property(has_package_name TARGET "${dependency}" PROPERTY EXPORT_FIND_PACKAGE_NAME SET)

        if(has_package_name)
            # The property overrides the derived package name. An empty value exports nothing.
            get_property(package_name TARGET "${dependency}" PROPERTY EXPORT_FIND_PACKAGE_NAME)
        elseif(NOT is_imported)
            # Targets defined in the same package are not exported.
            set(package_name "")
        endif()

        if("${package_name}" STREQUAL "")
            continue()
        endif()

        if(NOT has_package_name AND NOT ${package_name}_FOUND)
            message(FATAL_ERROR "${target_name}: Package '${package_name}' of '${dependency}' has not been found.")
        endif()

        list(APPEND export_dependencies "${package_name}")
    endforeach()

    if(ARG_EXECUTABLE)
        install(
            TARGETS "${target_name}" ${ARG_ADDITIONAL_INSTALL_TARGETS}
            DESTINATION "lib/${PROJECT_NAME}"
        )
    else()
        ament_export_targets("${export_name}" HAS_LIBRARY_TARGET)

        if(export_dependencies)
            list(REMOVE_DUPLICATES export_dependencies)
            ament_export_dependencies(${export_dependencies})
        endif()

        install(
            TARGETS "${target_name}" ${ARG_ADDITIONAL_INSTALL_TARGETS}
            EXPORT "${export_name}"
            LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
            ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
            RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
        )

        # Headers in a "detail" directory are private to the package and are not installed.
        install(
            DIRECTORY "include/"
            DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}"
            PATTERN "detail" EXCLUDE
            PATTERN "*/detail/*" EXCLUDE
            PATTERN "detail/*" EXCLUDE
        )

        # Install the additional public include directories, too.
        set(scope "PUBLIC")

        foreach(include_dir IN LISTS ARG_ADDITIONAL_INCLUDE_DIRS)
            if("${include_dir}" STREQUAL "PUBLIC" OR "${include_dir}" STREQUAL "INTERFACE" OR "${include_dir}" STREQUAL "PRIVATE")
                set(scope "${include_dir}")
                continue()
            endif()

            if("${scope}" STREQUAL "PRIVATE")
                continue()
            endif()

            install(
                DIRECTORY "${include_dir}/"
                DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}"
                PATTERN "detail" EXCLUDE
                PATTERN "*/detail/*" EXCLUDE
                PATTERN "detail/*" EXCLUDE)
        endforeach()
    endif()
endmacro()