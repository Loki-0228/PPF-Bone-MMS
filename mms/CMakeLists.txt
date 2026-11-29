cmake_minimum_required(VERSION 3.24)
project(PPFBoneMms LANGUAGES CXX RC)

if(NOT WIN32 OR NOT CMAKE_SIZEOF_VOID_P EQUAL 8 OR CMAKE_SYSTEM_PROCESSOR MATCHES "ARM64|aarch64" OR CMAKE_VS_PLATFORM_NAME MATCHES "^ARM")
    message(FATAL_ERROR "The MMS V1 plugin requires Windows x64.")
endif()

set(MMS_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../MMS-ABI-integration/sdk/mms" CACHE PATH
    "MMS SDK root containing include/mms/physics_backend.h")
set(PPF_BULLET_SOURCE_DIR "${MMS_SDK_DIR}/../../third_party/bullet3" CACHE PATH
    "Bullet source tree for collision geometry")
# Where the Rust bridge was built. The default is the repo cargo output
# directory, so a fresh checkout that ran "cargo build --release -p
# ppf-mms-bridge" configures without pointing at a developer-machine path.
# The previous default named a scratch workspace that gets cleaned up.
set(PPF_MMS_BRIDGE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../target/release" CACHE PATH
    "Directory containing CPU ppf_mms_bridge.dll")
set(PPF_MMS_BRIDGE_CUDA_DIR "" CACHE PATH
    "Optional directory containing CUDA ppf_mms_bridge.dll (staged as ppf_mms_bridge_cuda.dll)")
set(PPF_CUDA_BACKEND_DLL "" CACHE FILEPATH
    "Optional path to libsimbackend_cuda.dll")
set(PPF_CUDA_RUNTIME_DLL "" CACHE FILEPATH
    "Optional path to cudart64_12.dll or cudart64_13.dll")
if(NOT EXISTS "${MMS_SDK_DIR}/include/mms/physics_backend.h")
    message(FATAL_ERROR "Set MMS_SDK_DIR to an MMS SDK with mms.physics.backend 1.0.")
endif()
if(NOT EXISTS "${PPF_BULLET_SOURCE_DIR}/src/BulletCollision/CMakeLists.txt")
    message(FATAL_ERROR "Set PPF_BULLET_SOURCE_DIR to a Bullet 3 source checkout.")
endif()
if(NOT EXISTS "${PPF_MMS_BRIDGE_DIR}/ppf_mms_bridge.dll")
    message(FATAL_ERROR "Set PPF_MMS_BRIDGE_DIR to a directory with ppf_mms_bridge.dll.")
endif()

set(BULLET_PHYSICS_SOURCE_DIR "${PPF_BULLET_SOURCE_DIR}")
set(BULLET_VERSION 3.26)
if(EXISTS "${PPF_BULLET_SOURCE_DIR}/VERSION")
    file(STRINGS "${PPF_BULLET_SOURCE_DIR}/VERSION" BULLET_VERSION LIMIT_COUNT 1)
endif()
set(BUILD_SHARED_LIBS OFF)
set(INSTALL_LIBS OFF)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
add_subdirectory("${PPF_BULLET_SOURCE_DIR}/src/LinearMath" bullet-linear EXCLUDE_FROM_ALL)
add_subdirectory("${PPF_BULLET_SOURCE_DIR}/src/BulletCollision" bullet-collision EXCLUDE_FROM_ALL)

add_library(MmsPPFBone MODULE plugin.cpp ppf_kernels.cpp rigid_world.cpp collision_proxy.cpp bridge_adapter.cpp exports.def)
target_compile_features(MmsPPFBone PRIVATE cxx_std_20)
target_include_directories(MmsPPFBone PRIVATE "${MMS_SDK_DIR}/include" "../crates/ppf-mms-bridge/include")
target_include_directories(MmsPPFBone SYSTEM PRIVATE
    "${PPF_BULLET_SOURCE_DIR}/src" "../crates/ppf-cts-solver/src/kernels")
target_compile_definitions(MmsPPFBone PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
target_link_libraries(MmsPPFBone PRIVATE BulletCollision LinearMath)
set(package "${CMAKE_BINARY_DIR}/$<CONFIG>/PPFBone")
set_target_properties(MmsPPFBone PROPERTIES PREFIX ""
    RUNTIME_OUTPUT_DIRECTORY "${package}" LIBRARY_OUTPUT_DIRECTORY "${package}")
add_custom_target(stage_mms_bridge
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${package}"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${PPF_MMS_BRIDGE_DIR}/ppf_mms_bridge.dll" "${package}/ppf_mms_bridge.dll"
    VERBATIM)
if(PPF_MMS_BRIDGE_CUDA_DIR AND EXISTS "${PPF_MMS_BRIDGE_CUDA_DIR}/ppf_mms_bridge.dll")
    add_custom_command(TARGET stage_mms_bridge POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${PPF_MMS_BRIDGE_CUDA_DIR}/ppf_mms_bridge.dll" "${package}/ppf_mms_bridge_cuda.dll"
        VERBATIM)
endif()
if(PPF_CUDA_BACKEND_DLL AND EXISTS "${PPF_CUDA_BACKEND_DLL}")
    add_custom_command(TARGET stage_mms_bridge POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${PPF_CUDA_BACKEND_DLL}" "${package}/libsimbackend_cuda.dll"
        VERBATIM)
endif()
if(PPF_CUDA_RUNTIME_DLL AND EXISTS "${PPF_CUDA_RUNTIME_DLL}")
    get_filename_component(_cudart_name "${PPF_CUDA_RUNTIME_DLL}" NAME)
    add_custom_command(TARGET stage_mms_bridge POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${PPF_CUDA_RUNTIME_DLL}" "${package}/${_cudart_name}"
        VERBATIM)
endif()
add_dependencies(MmsPPFBone stage_mms_bridge)
include("${MMS_SDK_DIR}/cmake/embed_manifest.cmake")
mms_embed_plugin_manifest(MmsPPFBone plugin.json)
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/licenses")
configure_file("${PPF_BULLET_SOURCE_DIR}/LICENSE.txt" licenses/Bullet3-LICENSE.txt COPYONLY)
configure_file("../LICENSE" licenses/PPF-Bone-LICENSE.txt COPYONLY)
configure_file("../NOTICE_BONE_FORK.md" licenses/NOTICE_BONE_FORK.md COPYONLY)
add_custom_command(TARGET MmsPPFBone POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E copy_directory "${CMAKE_CURRENT_BINARY_DIR}/licenses" "${package}/licenses")

include(CTest)
if(BUILD_TESTING)
    add_executable(mms_ppf_smoke smoke_test.cpp)
    target_compile_features(mms_ppf_smoke PRIVATE cxx_std_20)
    target_include_directories(mms_ppf_smoke PRIVATE "${MMS_SDK_DIR}/include")
    target_compile_definitions(mms_ppf_smoke PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
    add_dependencies(mms_ppf_smoke MmsPPFBone)
    add_test(NAME mms_ppf_smoke COMMAND mms_ppf_smoke "$<TARGET_FILE:MmsPPFBone>")

    add_executable(mms_ppf_unload ../crates/ppf-mms-bridge/tests/unload_harness.cpp)
    target_compile_features(mms_ppf_unload PRIVATE cxx_std_20)
    target_compile_definitions(mms_ppf_unload PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
    target_include_directories(mms_ppf_unload PRIVATE "../crates/ppf-mms-bridge/include")
    add_dependencies(mms_ppf_unload stage_mms_bridge)
    foreach(mode IN ITEMS normal watch)
        add_test(NAME mms_ppf_unload_${mode} COMMAND mms_ppf_unload "${package}/ppf_mms_bridge.dll" ${mode})
        set_tests_properties(mms_ppf_unload_${mode} PROPERTIES TIMEOUT 90)
    endforeach()
endif()
