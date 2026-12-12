add_library(hidapi_openbsd
    ${HIDAPI_PUBLIC_HEADERS}
    hid.c
)
hidapi_configure_sanitizers(hidapi_openbsd)
if(HIDAPI_BUILD_AS_CXX)
    set_source_files_properties(hid.c PROPERTIES LANGUAGE CXX)
endif()
target_link_libraries(hidapi_openbsd PUBLIC hidapi_include)

find_package(Threads REQUIRED)

target_link_libraries(hidapi_openbsd PRIVATE Threads::Threads)

set_target_properties(hidapi_openbsd
    PROPERTIES
        EXPORT_NAME "openbsd"
        OUTPUT_NAME "hidapi"
        VERSION ${PROJECT_VERSION}
        SOVERSION ${PROJECT_VERSION_MAJOR}
        PUBLIC_HEADER "${HIDAPI_PUBLIC_HEADERS}"
)

# compatibility with find_package()
add_library(hidapi::openbsd ALIAS hidapi_openbsd)

if(HIDAPI_INSTALL_TARGETS)
    install(TARGETS hidapi_openbsd EXPORT hidapi
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        PUBLIC_HEADER DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/hidapi"
    )
endif()
