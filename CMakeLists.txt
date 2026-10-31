# Template version: 0.0.1
# Sets the version of CMakeLists.txt file.
# Never, under any circumstances, change this line. It is used by
# the module generation script to identify the template version.

#======================== Library configuration ===============================#
# Publicly included directories to provide headers include
set( OpAmp_PublicIncludeDirs

)


# Privately included directories to provide headers include
set( OpAmp_PrivateIncludeDirs
    ${CMAKE_CURRENT_SOURCE_DIR}
)


# Source files list for current library generation
set( OpAmp_SourceFiles
    OpAmp.c
    OpAmp_Reg.c
)


# List of public header files provided by the current library
set( OpAmp_PublicHeaders
    OpAmp_Types.h
    OpAmp_Port.h
    OpAmp_Pins.h
)


# List of dependent libraries that are publicly used by the current library
set( OpAmp_PublicDependentLibs
    Ral_Lib
)


# List of dependent libraries that are privately used by the current library
set( OpAmp_PrivateDependentLibs
    Rcc_Lib
    Gpio_Lib
    Dwt_Lib
)


#========================== Library generation ================================#
# Create library
add_library(OpAmp_Lib STATIC ${OpAmp_SourceFiles})


# Include necessary libraries to the target
target_link_libraries( OpAmp_Lib
    PUBLIC
        ${OpAmp_PublicDependentLibs}
    PRIVATE
        ${OpAmp_PrivateDependentLibs}
)


# Set public headers directory path in build folder
set(PUBLIC_HEADERS_DIR ${CMAKE_CURRENT_BINARY_DIR}/PublicHeaders)

# Generates the public headers directory in build folder
file(MAKE_DIRECTORY ${PUBLIC_HEADERS_DIR})

# Process all public headers
foreach(PublicHeader IN LISTS OpAmp_PublicHeaders)

    # Copy (or configure) only the public header there
    configure_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/${PublicHeader}
        ${PUBLIC_HEADERS_DIR}/${PublicHeader}
        COPYONLY
    )

endforeach()


# Set include directories for the created target
target_include_directories( OpAmp_Lib
    PUBLIC
        $<BUILD_INTERFACE:${PUBLIC_HEADERS_DIR}>
        $<INSTALL_INTERFACE:include>
        ${OpAmp_PublicIncludeDirs}
    PRIVATE
        ${OpAmp_PrivateIncludeDirs}
)


# Print status message
message(STATUS "OpAmp_Lib library created")

#========================= Documentation configuration ========================#
if(DOXYGEN_AVAILABLE STREQUAL "ON")
    Doxygen_AddPath("${CMAKE_CURRENT_SOURCE_DIR}/")
endif()

#========================= Unit tests configuration ===========================#
if(UNIT_TESTING_AVAILABLE STREQUAL "ON")
    UnitTesting_AddPath("${CMAKE_CURRENT_SOURCE_DIR}/Tests/UnitTests")
endif()

#===================== Integration tests configuration ========================#
if(INTEGRATION_TESTING_AVAILABLE STREQUAL "ON")
    IntegrationTesting_AddPath("${CMAKE_CURRENT_SOURCE_DIR}/Tests/IntegrationTests")
endif()
