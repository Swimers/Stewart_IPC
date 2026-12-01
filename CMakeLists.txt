cmake_minimum_required(VERSION 3.17.1)

project(RWCONTROL_QtHost VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC_SEARCH_PATHS ${CMAKE_CURRENT_SOURCE_DIR}/ui)

find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS
    Widgets Network SerialPort Charts
    3DCore 3DRender 3DInput 3DExtras)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS
    Widgets Network SerialPort Charts
    3DCore 3DRender 3DInput 3DExtras)

add_executable(RWCONTROL_QtHost
    src/main.cpp
    src/MainWindow.cpp
    src/MainWindow.h
    src/compensation/PoseCompensator.cpp
    src/compensation/PoseCompensator.h
    src/protocol/RwProtocol.cpp
    src/protocol/RwProtocol.h
    src/device/UdpClient.cpp
    src/device/UdpClient.h
    src/device/ImuSerialClient.cpp
    src/device/ImuSerialClient.h
    src/data/LegLengthCalculator.cpp
    src/data/LegLengthCalculator.h
    src/data/CsvRecorder.cpp
    src/data/CsvRecorder.h
    src/data/TargetState.cpp
    src/data/TargetState.h
    src/geometry/StewartGeometry.cpp
    src/geometry/StewartGeometry.h
    src/kinematics/ForwardKinematics.cpp
    src/kinematics/ForwardKinematics.h
    src/viz3d/StewartScene.cpp
    src/viz3d/StewartScene.h
    src/viz3d/StewartView3D.cpp
    src/viz3d/StewartView3D.h
    src/viz3d/realtime/RealtimePanel.cpp
    src/viz3d/realtime/RealtimePanel.h
    src/viz3d/realtime/CommandTrajectory.cpp
    src/viz3d/realtime/CommandTrajectory.h
    src/chart/TimeSeriesChart.cpp
    src/chart/TimeSeriesChart.h
    src/chart/ChartPanel.cpp
    src/chart/ChartPanel.h
    ui/MainWindow.ui
)

target_include_directories(RWCONTROL_QtHost PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(RWCONTROL_QtHost PRIVATE
    Qt${QT_VERSION_MAJOR}::Widgets
    Qt${QT_VERSION_MAJOR}::Network
    Qt${QT_VERSION_MAJOR}::SerialPort
    Qt${QT_VERSION_MAJOR}::Charts
    Qt${QT_VERSION_MAJOR}::3DCore
    Qt${QT_VERSION_MAJOR}::3DRender
    Qt${QT_VERSION_MAJOR}::3DInput
    Qt${QT_VERSION_MAJOR}::3DExtras
)

include(CTest)
if(BUILD_TESTING)
    add_executable(CommandTrajectoryTest
        tests_realtime/CommandTrajectoryTest.cpp
        src/viz3d/realtime/CommandTrajectory.cpp
        src/geometry/StewartGeometry.cpp
        src/kinematics/ForwardKinematics.cpp
    )
    target_include_directories(CommandTrajectoryTest PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(CommandTrajectoryTest PRIVATE Qt${QT_VERSION_MAJOR}::Core Qt${QT_VERSION_MAJOR}::Gui)
    if(MSVC)
        target_compile_options(CommandTrajectoryTest PRIVATE /source-charset:utf-8 /execution-charset:utf-8)
    endif()
    add_test(NAME CommandTrajectoryTest COMMAND CommandTrajectoryTest)
endif()

if(MSVC)
    # /utf-8 alone isn't enough on some VS2017 14.16 toolsets running on a CN
    # Windows host — cl.exe still reads source as cp936. Spelling out the two
    # halves explicitly forces UTF-8 unambiguously. (/utf-8 and the explicit
    # pair are mutually exclusive on the CLI.)
    target_compile_options(RWCONTROL_QtHost PRIVATE
        /source-charset:utf-8
        /execution-charset:utf-8
    )
endif()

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
        "${CMAKE_CURRENT_SOURCE_DIR}/config/motion/motion_script_example.json"
        "${CMAKE_CURRENT_SOURCE_DIR}/config/motion/motion_script_roll_pitch_grid.json"
        "$<TARGET_FILE_DIR:RWCONTROL_QtHost>/config/motion"
)
