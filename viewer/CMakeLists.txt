cmake_minimum_required(VERSION 3.21)
project(NCSlicer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

include(GNUInstallDirs)

find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGL OpenGLWidgets)

qt_add_executable(NCSlicer
    main.cpp
    main_window.cpp
    main_window.hpp
    linear_pattern.cpp
    print_view.cpp
    print_view.hpp
    view_controls.cpp
    view_contours.cpp
    view_contours.hpp
    scene.cpp
    scene.hpp
    workshop_geometry.cpp
    workshop_geometry.hpp
    hollow_panel.cpp
    manual_support_edit.cpp
    platform_layout.cpp
    platform_layout.hpp
    live_slicer.cpp
    live_slicer.hpp
    support_engine.hpp
    support_preview.cpp
    support_preview.hpp
    support_preview_raster.hpp
    icons.qrc)
target_link_libraries(NCSlicer PRIVATE
    Qt6::Widgets
    Qt6::OpenGL
    Qt6::OpenGLWidgets)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(NCSlicer PRIVATE -Wall -Wextra -Wpedantic)
endif()

set_target_properties(NCSlicer PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../target/release")

set(NCSLICER_EXECUTABLE "${CMAKE_INSTALL_FULL_BINDIR}/NCSlicer")
set(NCSLICER_ICON "ncslicer")
configure_file(NCSlicer.desktop.in "${CMAKE_CURRENT_BINARY_DIR}/NCSlicer.desktop" @ONLY)
install(TARGETS NCSlicer RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/NCSlicer.desktop"
    DESTINATION "${CMAKE_INSTALL_DATADIR}/applications")
install(FILES icons/applogo.svg
    DESTINATION "${CMAKE_INSTALL_DATADIR}/icons/hicolor/scalable/apps" RENAME ncslicer.svg)

get_filename_component(NCSLICER_LOCAL_EXECUTABLE
    "${CMAKE_CURRENT_SOURCE_DIR}/../target/release/NCSlicer" ABSOLUTE)
get_filename_component(NCSLICER_LOCAL_ICON "${CMAKE_CURRENT_SOURCE_DIR}/icons/applogo.svg" ABSOLUTE)
set(NCSLICER_EXECUTABLE "${NCSLICER_LOCAL_EXECUTABLE}")
set(NCSLICER_ICON "${NCSLICER_LOCAL_ICON}")
configure_file(NCSlicer.desktop.in "${CMAKE_CURRENT_BINARY_DIR}/NCSlicer-local.desktop" @ONLY)
file(CHMOD "${CMAKE_CURRENT_BINARY_DIR}/NCSlicer-local.desktop"
    PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)

if(UNIX)
    # Existing launch shortcuts should open the current GUI too.
    add_custom_command(TARGET NCSlicer POST_BUILD
        BYPRODUCTS
            "${CMAKE_CURRENT_SOURCE_DIR}/../target/release/anycubic-viewer"
            "${CMAKE_CURRENT_SOURCE_DIR}/../target/release/NCSlicer.desktop"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_CURRENT_BINARY_DIR}/NCSlicer-local.desktop"
            "${CMAKE_CURRENT_SOURCE_DIR}/../target/release/NCSlicer.desktop"
        COMMAND "${CMAKE_COMMAND}" -E create_symlink
            "$<TARGET_FILE_NAME:NCSlicer>" "$<TARGET_FILE_DIR:NCSlicer>/anycubic-viewer.new"
        COMMAND "${CMAKE_COMMAND}" -E rename
            "$<TARGET_FILE_DIR:NCSlicer>/anycubic-viewer.new" "$<TARGET_FILE_DIR:NCSlicer>/anycubic-viewer"
        VERBATIM)
endif()
