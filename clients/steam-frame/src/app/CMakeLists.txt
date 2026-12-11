# SPDX-License-Identifier: MPL-2.0
#
# The headset application. Vulkan comes from the system (SteamOS ships the loader); the OpenXR loader
# is built from the Khronos SDK and linked statically, so the package carries no loader of its own.

find_package(Vulkan REQUIRED)
find_program(GLSLANG_VALIDATOR NAMES glslangValidator glslang REQUIRED)
find_package(PkgConfig)
if(PkgConfig_FOUND)
    pkg_check_modules(PIPEWIRE IMPORTED_TARGET libpipewire-0.3)
endif()

include(FetchContent)
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_API_LAYERS OFF CACHE BOOL "" FORCE)
set(DYNAMIC_LOADER OFF CACHE BOOL "" FORCE)
set(BUILD_WITH_SYSTEM_JSONCPP OFF CACHE BOOL "" FORCE)
set(BUILD_WITH_WAYLAND_HEADERS OFF CACHE BOOL "" FORCE)
set(BUILD_WITH_XCB_HEADERS OFF CACHE BOOL "" FORCE)
set(BUILD_WITH_XLIB_HEADERS OFF CACHE BOOL "" FORCE)
set(PRESENTATION_BACKEND "" CACHE STRING "" FORCE)
FetchContent_Declare(OpenXR
    GIT_REPOSITORY https://github.com/KhronosGroup/OpenXR-SDK.git
    GIT_TAG release-1.1.61
    GIT_SHALLOW ON)
FetchContent_MakeAvailable(OpenXR)

# ---- Shaders -> SPIR-V headers
set(OXRF_SHADER_DIR ${CMAKE_CURRENT_BINARY_DIR}/shaders)
file(MAKE_DIRECTORY ${OXRF_SHADER_DIR})
set(OXRF_SHADER_HEADERS)
foreach(stage vert frag)
    set(source ${CMAKE_CURRENT_SOURCE_DIR}/shaders/stream.${stage})
    set(output ${OXRF_SHADER_DIR}/stream_${stage}.h)
    add_custom_command(
        OUTPUT ${output}
        COMMAND ${GLSLANG_VALIDATOR} -V --target-env vulkan1.1 --vn kStream_${stage} -o ${output} ${source}
        DEPENDS ${source}
        COMMENT "Compiling stream.${stage}")
    list(APPEND OXRF_SHADER_HEADERS ${output})
endforeach()
add_custom_target(oxrf_shaders DEPENDS ${OXRF_SHADER_HEADERS})

add_executable(oxrsys-frame
    main.cpp
    XrApp.cpp
    VulkanContext.cpp
    StreamRenderer.cpp
    DecodeThread.cpp
    AudioOutput.cpp
)
add_dependencies(oxrsys-frame oxrf_shaders)
target_include_directories(oxrsys-frame PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OXRF_SHADER_DIR})
# {VK_STRUCTURE_TYPE_...} / {XR_TYPE_...} initialization intentionally zero-fills the rest.
target_compile_options(oxrsys-frame PRIVATE ${OXRF_WARNINGS} -Wno-missing-field-initializers)
target_compile_definitions(oxrsys-frame PRIVATE XR_USE_GRAPHICS_API_VULKAN)
target_link_libraries(oxrsys-frame PRIVATE oxrf_core oxrf_decode Vulkan::Vulkan openxr_loader
                      ${CMAKE_DL_LIBS})
if(TARGET PkgConfig::PIPEWIRE)
    target_link_libraries(oxrsys-frame PRIVATE PkgConfig::PIPEWIRE)
    target_compile_definitions(oxrsys-frame PRIVATE OXRF_HAVE_PIPEWIRE=1)
endif()
target_link_options(oxrsys-frame PRIVATE -static-libstdc++ -static-libgcc)

install(TARGETS oxrsys-frame RUNTIME DESTINATION bin)
install(PROGRAMS ${CMAKE_CURRENT_SOURCE_DIR}/../../packaging/oxrsys-frame.sh DESTINATION bin)
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../packaging/README.txt DESTINATION .)
