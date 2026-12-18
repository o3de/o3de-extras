#
# Copyright (c) Contributors to the Open 3D Engine Project.
# For complete copyright and license terms please see the LICENSE at the root of this distribution.
#
# SPDX-License-Identifier: Apache-2.0 OR MIT
#
#

# Add Optick dependency using the engine's FetchContent wrapper.
# The patch exposes some internals of Optick for better integration with O3DE.
o3de_fetch_content(Optick
    VERSION "1.4.0+"
    LICENSE "MIT"
    GIT "https://github.com/bombomby/optick.git"
    GIT_HASH "8abd28dee1a4034c973a3d32cd1777118e72df7e"
    PATCH_FILES "${CMAKE_CURRENT_SOURCE_DIR}/optick.patch"
)

set(OPTICK_ENABLED ON)
set(OPTICK_BUILD_GUI_APP OFF)
set(OPTICK_INSTALL_TARGETS OFF)

# Optick declares cmake_minimum_required(VERSION 3.2), which CMake 4.0+ rejects.
# Raise the policy minimum for the Optick configure step only.
# CMP0077 NEW lets the OPTICK_* variables above take precedence over Optick's option() defaults.
set(CMAKE_POLICY_VERSION_MINIMUM 3.10)
set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)

FetchContent_MakeAvailable(Optick)

unset(CMAKE_POLICY_VERSION_MINIMUM)
unset(CMAKE_POLICY_DEFAULT_CMP0077)

# Let's not clutter the root of any IDE folder structure with 3rd party dependencies
# Setting the FOLDER makes it show up there in the solution build in VS and similarly
# any other IDEs that organize in folders.
set_target_properties(
        OptickCore 
    PROPERTIES 
        FOLDER "3rdParty Dependencies"
)

# O3DE compiles with hidden symbol visibility by default, and Optick's OPTICK_API is empty
# on non-MSVC platforms, so OptickCore needs default visibility to export its API.
if(O3DE_COMPILE_OPTION_EXPORT_SYMBOLS)
    target_compile_options(OptickCore ${O3DE_COMPILE_OPTION_EXPORT_SYMBOLS})
endif()

ly_add_target(
    NAME ${gem_name}.Static STATIC
    NAMESPACE Gem
    FILES_CMAKE
        optickprofiler_files.cmake
    INCLUDE_DIRECTORIES
        PUBLIC
            Include
        PRIVATE
            Source
    BUILD_DEPENDENCIES
        PUBLIC
            AZ::AzCore
            AZ::AzFramework
            OptickCore
)

ly_add_target(
    NAME ${gem_name} ${PAL_TRAIT_MONOLITHIC_DRIVEN_MODULE_TYPE}
    NAMESPACE Gem
    FILES_CMAKE
        optickprofiler_shared_files.cmake
    INCLUDE_DIRECTORIES
        PUBLIC
            Include
        PRIVATE
            Source
    BUILD_DEPENDENCIES
        PRIVATE
            Gem::${gem_name}.Static
)

ly_add_source_properties(
    SOURCES
        Source/ProfilerModule.cpp
    PROPERTY COMPILE_DEFINITIONS
        VALUES
            O3DE_GEM_NAME=${gem_name}
            O3DE_GEM_VERSION=${gem_version})

ly_create_alias(NAME ${gem_name}.Servers NAMESPACE Gem TARGETS Gem::${gem_name})
ly_create_alias(NAME ${gem_name}.Builders NAMESPACE Gem TARGETS Gem::${gem_name})
ly_create_alias(NAME ${gem_name}.Clients NAMESPACE Gem TARGETS Gem::${gem_name})
ly_create_alias(NAME ${gem_name}.Unified NAMESPACE Gem TARGETS Gem::${gem_name})
ly_create_alias(NAME ${gem_name}.Tools NAMESPACE Gem TARGETS Gem::${gem_name})
