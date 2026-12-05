cmake_minimum_required(VERSION 3.17.1)

project(RWCONTROL_QtHost VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC_SEARCH_PATHS ${CMAKE_CURRENT_SOURCE_DIR}/ui)

include(CTest)
option(BUILD_DESKTOP "Build the Qt Widgets operator application" ON)
find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Core)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Gui)
if(MSVC)
    add_compile_options(/source-charset:utf-8 /execution-charset:utf-8)
endif()

find_package(Threads REQUIRED)

add_library(stewart_core STATIC
    src/protocol/RwProtocol.cpp
    src/geometry/StewartGeometry.cpp
    src/kinematics/ForwardKinematics.cpp
    src/data/LegLengthCalculator.cpp
    src/compensation/PoseCompensator.cpp
    src/viz3d/realtime/CommandTrajectory.cpp)
target_include_directories(stewart_core PUBLIC src)
target_link_libraries(stewart_core PUBLIC Qt${QT_VERSION_MAJOR}::Core Qt${QT_VERSION_MAJOR}::Gui)

if(BUILD_TESTING)
    add_executable(RecordingSessionTest tests_realtime/RecordingSessionTest.cpp src/data/CsvWriter.cpp)
    target_link_libraries(RecordingSessionTest PRIVATE stewart_core Threads::Threads)
    add_test(NAME RecordingSessionTest COMMAND RecordingSessionTest)
    set_tests_properties(RecordingSessionTest PROPERTIES TIMEOUT 15)
    add_executable(CommandTrajectoryTest tests_realtime/CommandTrajectoryTest.cpp)
    target_link_libraries(CommandTrajectoryTest PRIVATE stewart_core)
    add_test(NAME CommandTrajectoryTest COMMAND CommandTrajectoryTest)
endif()
if(NOT BUILD_DESKTOP)
    return()
endif()
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Widgets Network SerialPort Charts
    3DCore 3DRender 3DInput 3DExtras)
add_library(stewart_desktop STATIC
    src/MainWindowWorkspace.cpp
    src/MainWindowMotionScript.cpp
    src/MainWindow.cpp
    src/MainWindow.h
    src/compensation/PoseCompensator.h
    src/protocol/RwProtocol.h
    src/device/UdpClient.cpp
    src/device/UdpClient.h
    src/device/ImuSerialClient.cpp
    src/device/ImuSerialClient.h
    src/data/LegLengthCalculator.h
    src/data/CsvWriter.cpp
    src/data/CsvRecorder.cpp
    src/data/CsvRecorder.h
    src/data/TargetState.cpp
    src/data/TargetState.h
    src/geometry/StewartGeometry.h
    src/kinematics/ForwardKinematics.h
    src/viz3d/StewartScene.cpp
    src/viz3d/StewartScene.h
    src/viz3d/StewartView3D.cpp
    src/viz3d/StewartView3D.h
    src/viz3d/realtime/RealtimePanel.cpp
    src/viz3d/realtime/RealtimePanel.h
    src/viz3d/realtime/CommandTrajectory.h
    src/chart/TimeSeriesChart.cpp
    src/chart/TimeSeriesChart.h
    src/chart/ChartPanel.cpp
    src/chart/ChartPanel.h
    ui/MainWindow.ui
)

target_include_directories(stewart_desktop PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(stewart_desktop PUBLIC
    stewart_core Threads::Threads
    Qt${QT_VERSION_MAJOR}::Widgets
    Qt${QT_VERSION_MAJOR}::Network
    Qt${QT_VERSION_MAJOR}::SerialPort
    Qt${QT_VERSION_MAJOR}::Charts
    Qt${QT_VERSION_MAJOR}::3DCore
    Qt${QT_VERSION_MAJOR}::3DRender
    Qt${QT_VERSION_MAJOR}::3DInput
    Qt${QT_VERSION_MAJOR}::3DExtras
)

add_executable(RWCONTROL_QtHost src/main.cpp)
target_link_libraries(RWCONTROL_QtHost PRIVATE stewart_desktop)

if(BUILD_TESTING)
    add_executable(AcquisitionTest tests_realtime/AcquisitionTest.cpp)
    target_link_libraries(AcquisitionTest PRIVATE stewart_desktop)
    add_dependencies(AcquisitionTest RWCONTROL_QtHost)
    add_test(NAME AcquisitionTest COMMAND AcquisitionTest)
    set_tests_properties(AcquisitionTest PROPERTIES TIMEOUT 35)
    add_test(NAME ScriptCompensationTest COMMAND AcquisitionTest --script-compensation)
    set_tests_properties(ScriptCompensationTest PROPERTIES TIMEOUT 15)
    add_test(NAME ModelAndGeometrySelfTest COMMAND RWCONTROL_QtHost --selftest)
    add_executable(AnoV8AcquisitionTest tests_realtime/AnoV8AcquisitionTest.cpp)
    target_link_libraries(AnoV8AcquisitionTest PRIVATE stewart_desktop)
    add_test(NAME AnoV8AcquisitionTest COMMAND AnoV8AcquisitionTest)
endif()
install(TARGETS RWCONTROL_QtHost RUNTIME DESTINATION .)
install(DIRECTORY config/ DESTINATION config FILES_MATCHING PATTERN "*.json")
install(FILES README.md DESTINATION .)
install(DIRECTORY doc/ DESTINATION doc FILES_MATCHING PATTERN "*.md")

if(WIN32)
    set_target_properties(RWCONTROL_QtHost PROPERTIES
        WIN32_EXECUTABLE TRUE
    )
endif()

add_custom_command(TARGET RWCONTROL_QtHost POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:RWCONTROL_QtHost>/config/fnn" "$<TARGET_FILE_DIR:RWCONTROL_QtHost>/config/motion"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/config/motion/sine_motion_presets.json"
        "$<TARGET_FILE_DIR:RWCONTROL_QtHost>/config/motion/sine_motion_presets.json"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/config/fnn/pose_compensation_model.json"
        "$<TARGET_FILE_DIR:RWCONTROL_QtHost>/config/fnn/pose_compensation_model.json"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/config/fnn/aqpso_sofnn_attitude_compensation_model.json"
        "$<TARGET_FILE_DIR:RWCONTROL_QtHost>/config/fnn/aqpso_sofnn_attitude_compensation_model.json"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/config/fnn/script_static_attitude_compensation_model.json"
        "$<TARGET_FILE_DIR:RWCONTROL_QtHost>/config/fnn/script_static_attitude_compensation_model.json"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/config/motion/motion_script_example.json"
        "${CMAKE_CURRENT_SOURCE_DIR}/config/motion/motion_script_roll_pitch_grid.json"
        "${CMAKE_CURRENT_SOURCE_DIR}/config/motion/motion_script_roll_pitch_grid_sparse.json"
        "${CMAKE_CURRENT_SOURCE_DIR}/config/motion/motion_script_fixed_point_pointing.json"
        "${CMAKE_CURRENT_SOURCE_DIR}/config/motion/motion_script_repeatability.json"
        "${CMAKE_CURRENT_SOURCE_DIR}/config/motion/motion_script_imu_mount_calibration.json"
        "$<TARGET_FILE_DIR:RWCONTROL_QtHost>/config/motion"
)
