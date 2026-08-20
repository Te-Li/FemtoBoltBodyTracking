cmake_minimum_required(VERSION 3.15)
project(FemtoBoltRgbJointDemo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:/utf-8>")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/bin)

set(K4A_SDK_ROOT "C:/Program Files/Azure Kinect SDK v1.4.1" CACHE PATH "K4A SDK root")
set(K4ABT_SDK_ROOT "D:/Program Files/Azure Kinect Body Tracking SDK" CACHE PATH "K4ABT SDK root")
set(K4A_WRAPPER_BIN
    "${CMAKE_CURRENT_SOURCE_DIR}/../downloads/OrbbecK4AWrapper/v2.0.12/bin"
    CACHE PATH "Orbbec K4A Wrapper bin directory")

find_path(K4A_INCLUDE_DIR k4a/k4a.h HINTS "${K4A_SDK_ROOT}" PATH_SUFFIXES sdk/include include REQUIRED)
find_library(K4A_LIBRARY k4a HINTS "${K4A_SDK_ROOT}"
    PATH_SUFFIXES sdk/windows-desktop/amd64/release/lib lib REQUIRED)
find_path(K4ABT_INCLUDE_DIR k4abt.h HINTS "${K4ABT_SDK_ROOT}" PATH_SUFFIXES sdk/include include REQUIRED)
find_library(K4ABT_LIBRARY k4abt HINTS "${K4ABT_SDK_ROOT}"
    PATH_SUFFIXES sdk/windows-desktop/amd64/release/lib lib REQUIRED)

add_library(FemtoBodyTracker STATIC FemtoBodyTracker.cpp BodyReIdentifier.cpp)
target_include_directories(FemtoBodyTracker PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR} ${K4A_INCLUDE_DIR} ${K4ABT_INCLUDE_DIR})
target_link_libraries(FemtoBodyTracker PUBLIC ${K4A_LIBRARY} ${K4ABT_LIBRARY})
set(K4ABT_MODEL_FILE "${K4ABT_SDK_ROOT}/tools/dnn_model_2_0_op11.onnx" CACHE FILEPATH
    "Body Tracking ONNX model; use an ASCII-only path because K4ABT 1.1.2 cannot reliably open Unicode paths")
if(NOT EXISTS "${K4ABT_MODEL_FILE}")
    message(FATAL_ERROR "K4ABT model does not exist: ${K4ABT_MODEL_FILE}")
endif()
target_compile_definitions(FemtoBodyTracker PRIVATE
    FEMTO_K4ABT_MODEL_PATH="${K4ABT_MODEL_FILE}")

add_library(FemtoRecorder STATIC SessionRecorder.cpp)
target_include_directories(FemtoRecorder PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(FemtoRecorder PUBLIC FemtoBodyTracker
    mfplat mfreadwrite mfuuid user32 gdi32 ole32)
target_compile_definitions(FemtoRecorder PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)

add_executable(FemtoBoltRgbJointDemo main.cpp RgbPreview.cpp)
target_link_libraries(FemtoBoltRgbJointDemo PRIVATE FemtoRecorder
    user32 gdi32 ole32 shell32 comctl32)
target_link_libraries(FemtoBodyTracker PRIVATE windowscodecs ole32)
target_compile_definitions(FemtoBoltRgbJointDemo PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)

include(CTest)
if(BUILD_TESTING)
    add_executable(FemtoRecorderTests RecorderTests.cpp)
    target_link_libraries(FemtoRecorderTests PRIVATE FemtoRecorder)
    target_compile_definitions(FemtoRecorderTests PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
    add_test(NAME RecorderSerialization COMMAND FemtoRecorderTests)
    add_test(NAME RecorderSyntheticMp4 COMMAND FemtoRecorderTests --mp4)
endif()

set(K4ABT_TOOLS "${K4ABT_SDK_ROOT}/tools")
file(GLOB K4ABT_DLLS CONFIGURE_DEPENDS "${K4ABT_TOOLS}/*.dll")
foreach(dll IN LISTS K4ABT_DLLS)
    add_custom_command(TARGET FemtoBoltRgbJointDemo POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different "${dll}" "$<TARGET_FILE_DIR:FemtoBoltRgbJointDemo>")
endforeach()
if(EXISTS "${K4ABT_TOOLS}/dnn_model_2_0_op11.onnx")
    add_custom_command(TARGET FemtoBoltRgbJointDemo POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different "${K4ABT_TOOLS}/dnn_model_2_0_op11.onnx"
            "$<TARGET_FILE_DIR:FemtoBoltRgbJointDemo>")
endif()

# Copy the new Orbbec Wrapper last, so an old k4a.dll from K4ABT tools cannot win.
foreach(file IN ITEMS k4a.dll k4arecord.dll depthengine_2_0.dll OrbbecSDK.dll OrbbecSDKConfig.xml)
    if(EXISTS "${K4A_WRAPPER_BIN}/${file}")
        add_custom_command(TARGET FemtoBoltRgbJointDemo POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different "${K4A_WRAPPER_BIN}/${file}"
                "$<TARGET_FILE_DIR:FemtoBoltRgbJointDemo>")
    endif()
endforeach()
if(EXISTS "${K4A_WRAPPER_BIN}/extensions")
    add_custom_command(TARGET FemtoBoltRgbJointDemo POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${K4A_WRAPPER_BIN}/extensions"
            "$<TARGET_FILE_DIR:FemtoBoltRgbJointDemo>/extensions")
endif()

set_property(DIRECTORY PROPERTY VS_STARTUP_PROJECT FemtoBoltRgbJointDemo)
