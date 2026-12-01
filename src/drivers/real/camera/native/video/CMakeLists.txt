cmake_minimum_required(VERSION 3.16)
project(lingtu_camera_video LANGUAGES CXX)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
  message(FATAL_ERROR "lingtu_camera_video consumes Linux POSIX camera SHM")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Threads REQUIRED)
find_package(PkgConfig QUIET)
include("${CMAKE_CURRENT_LIST_DIR}/../../../../../../scripts/build/cmake/settings.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/../../../../../../cmake/LingTuZenoh.cmake")

add_library(lingtu_video_encoder STATIC encoder.cpp)
target_include_directories(lingtu_video_encoder PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(lingtu_video_encoder PUBLIC Threads::Threads rt "$<BUILD_INTERFACE:lingtu_settings>")
target_compile_options(lingtu_video_encoder PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_executable(lingtu_camera_video main.cpp)
target_link_libraries(lingtu_camera_video PRIVATE lingtu_video_encoder)
target_compile_options(lingtu_camera_video PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_library(lingtu_video_enc_backend STATIC video_encoder_backend.cpp)
target_include_directories(lingtu_video_enc_backend PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(lingtu_video_enc_backend PUBLIC Threads::Threads)
target_compile_options(lingtu_video_enc_backend PRIVATE -Wall -Wextra -Wpedantic -Werror)

if(PkgConfig_FOUND)
  pkg_check_modules(X264 QUIET IMPORTED_TARGET x264)
endif()
if(TARGET PkgConfig::X264)
  target_compile_definitions(lingtu_video_enc_backend PUBLIC LINGTU_HAS_X264)
  target_link_libraries(lingtu_video_enc_backend PUBLIC PkgConfig::X264)
else()
  find_path(X264_INCLUDE_DIR NAMES x264.h)
  find_library(X264_LIBRARY NAMES x264)
  if(X264_INCLUDE_DIR AND X264_LIBRARY)
    target_compile_definitions(lingtu_video_enc_backend PUBLIC LINGTU_HAS_X264)
    target_include_directories(lingtu_video_enc_backend PUBLIC "${X264_INCLUDE_DIR}")
    target_link_libraries(lingtu_video_enc_backend PUBLIC "${X264_LIBRARY}")
  endif()
endif()

find_path(HOBOT_MC_INCLUDE_DIR NAMES hb_media_basic_types.h PATHS /usr/hobot/include NO_DEFAULT_PATH)
if(NOT HOBOT_MC_INCLUDE_DIR)
  find_path(HOBOT_MC_INCLUDE_DIR NAMES hb_media_basic_types.h)
endif()
find_library(HOBOT_MULTIMEDIA_LIBRARY NAMES multimedia PATHS /usr/hobot/lib NO_DEFAULT_PATH)
if(NOT HOBOT_MULTIMEDIA_LIBRARY)
  find_library(HOBOT_MULTIMEDIA_LIBRARY NAMES multimedia)
endif()
if(HOBOT_MC_INCLUDE_DIR AND EXISTS "${HOBOT_MC_INCLUDE_DIR}/hb_media_codec.h" AND HOBOT_MULTIMEDIA_LIBRARY)
  target_compile_definitions(lingtu_video_enc_backend PUBLIC LINGTU_HAS_HOBOT_MEDIACODEC)
  target_include_directories(lingtu_video_enc_backend PUBLIC "${HOBOT_MC_INCLUDE_DIR}")
  target_link_libraries(lingtu_video_enc_backend PUBLIC "${HOBOT_MULTIMEDIA_LIBRARY}")
  find_library(HOBOT_HBMEM_LIBRARY NAMES hbmem PATHS /usr/hobot/lib NO_DEFAULT_PATH)
  if(NOT HOBOT_HBMEM_LIBRARY)
    find_library(HOBOT_HBMEM_LIBRARY NAMES hbmem)
  endif()
  if(HOBOT_HBMEM_LIBRARY)
    target_link_libraries(lingtu_video_enc_backend PUBLIC "${HOBOT_HBMEM_LIBRARY}")
  endif()
endif()

add_executable(lingtu_video_enc video_enc.cpp)
target_include_directories(lingtu_video_enc PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(lingtu_video_enc PRIVATE
  lingtu_video_enc_backend
  lingtu_zenoh_contracts
  Threads::Threads
  rt
  "$<BUILD_INTERFACE:lingtu_settings>")
target_compile_options(lingtu_video_enc PRIVATE -Wall -Wextra -Wpedantic -Werror)

add_executable(lingtu_camera_webrtc webrtc_main.cpp)
target_include_directories(lingtu_camera_webrtc PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(lingtu_camera_webrtc PRIVATE
  Threads::Threads
  "$<BUILD_INTERFACE:lingtu_settings>")
target_compile_options(lingtu_camera_webrtc PRIVATE -Wall -Wextra -Wpedantic -Werror)

install(TARGETS
  lingtu_camera_video
  lingtu_video_enc
  lingtu_camera_webrtc
  RUNTIME DESTINATION bin
  COMPONENT lingtu_runtime)

include(CTest)
if(BUILD_TESTING)
  set(tests "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../../tests/drivers/cpp/camera/native")
  foreach(test shm_reader video_encoder)
    add_executable(test_${test} "${tests}/test_${test}.cpp")
    target_link_libraries(test_${test} PRIVATE lingtu_video_encoder)
    target_compile_options(test_${test} PRIVATE -Wall -Wextra -Wpedantic -Werror -UNDEBUG)
    add_test(NAME camera_${test} COMMAND test_${test})
    set_tests_properties(camera_${test} PROPERTIES TIMEOUT 20)
  endforeach()

  add_executable(test_video_enc_backend "${tests}/test_video_enc_backend.cpp")
  target_link_libraries(test_video_enc_backend PRIVATE lingtu_video_enc_backend)
  target_compile_options(test_video_enc_backend PRIVATE -Wall -Wextra -Wpedantic -Werror -UNDEBUG)
  add_test(NAME camera_video_enc_backend COMMAND test_video_enc_backend)
  set_tests_properties(camera_video_enc_backend PROPERTIES TIMEOUT 20)

  add_executable(video_fixture "${tests}/video_fixture.cpp")
  target_include_directories(video_fixture PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/..")
  target_link_libraries(video_fixture PRIVATE Threads::Threads rt)
  target_compile_options(video_fixture PRIVATE -Wall -Wextra -Wpedantic -Werror)

  find_package(Python3 COMPONENTS Interpreter REQUIRED)
  add_test(NAME camera_video_cli COMMAND "${Python3_EXECUTABLE}"
    "${tests}/test_video_cli.py" --video "$<TARGET_FILE:lingtu_camera_video>"
    --fixture "$<TARGET_FILE:video_fixture>")
  set_tests_properties(camera_video_cli PROPERTIES TIMEOUT 30)

  find_program(LINGTU_VIDEO_FFMPEG NAMES ffmpeg)
  if(LINGTU_VIDEO_FFMPEG)
    add_test(NAME camera_video_h264 COMMAND "${Python3_EXECUTABLE}"
      "${tests}/test_video_cli.py" --video "$<TARGET_FILE:lingtu_camera_video>"
      --fixture "$<TARGET_FILE:video_fixture>" --ffmpeg "${LINGTU_VIDEO_FFMPEG}"
      --artifacts "${CMAKE_CURRENT_BINARY_DIR}/artifacts")
    set_tests_properties(camera_video_h264 PROPERTIES TIMEOUT 45)
  endif()
endif()
