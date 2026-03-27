cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME xunjixiaoche)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        app/car_def.c
        app/car_def.h)

# Gather sources and headers from user directories
file(GLOB_RECURSE USER_SOURCES CONFIGURE_DEPENDS
    "app/*.c" "app/*.s" "app/*.S" "app/*.h"
    "app/**/*.c" "app/**/*.s" "app/**/*.S" "app/**/*.h"
    "bsp/*.c" "bsp/*.s" "bsp/*.S" "bsp/*.h"
    "bsp/**/*.c" "bsp/**/*.s" "bsp/**/*.S" "bsp/**/*.h"
    "module/*.c" "module/*.s" "module/*.S" "module/*.h"
    "module/**/*.c" "module/**/*.s" "module/**/*.S" "module/**/*.h"
)

# Gather user include directories recursively so newly added peripheral folders
# under app/bsp/module are automatically available in the compiler include path.
file(GLOB_RECURSE USER_HEADERS CONFIGURE_DEPENDS
    "app/**/*.h"
    "bsp/**/*.h"
    "module/**/*.h"
)

set(USER_INCLUDE_DIRS)
foreach(header ${USER_HEADERS})
    get_filename_component(header_dir ${header} DIRECTORY)
    list(APPEND USER_INCLUDE_DIRS ${header_dir})
endforeach()
list(REMOVE_DUPLICATES USER_INCLUDE_DIRS)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${USER_SOURCES}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "app"
    "bsp"
    "module"
    ${USER_INCLUDE_DIRS}
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
