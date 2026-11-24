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
    src/chart/TimeSeriesChart.cpp
    src/chart/TimeSeriesChart.h
    src/chart/ChartPanel.cpp
    src/chart/ChartPanel.h
    src/widgets/GeometryParamsWidget.cpp
    src/widgets/GeometryParamsWidget.h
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
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:RWCONTROL_QtHost>/config"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/config/sine_motion_presets.json"
        "$<TARGET_FILE_DIR:RWCONTROL_QtHost>/config/sine_motion_presets.json"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/config/pose_compensation_model.json"
        "$<TARGET_FILE_DIR:RWCONTROL_QtHost>/config/pose_compensation_model.json"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/config/aqpso_sofnn_attitude_compensation_model.json"
        "$<TARGET_FILE_DIR:RWCONTROL_QtHost>/config/aqpso_sofnn_attitude_compensation_model.json"
)
