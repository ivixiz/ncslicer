cmake_minimum_required(VERSION 3.21)
project(NCSlicer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGL OpenGLWidgets)

qt_add_executable(NCSlicer
    main.cpp
    main_window.cpp
    main_window.hpp
    print_view.cpp
    print_view.hpp
    scene.cpp
    scene.hpp
    workshop_geometry.cpp
    workshop_geometry.hpp
    hollow_panel.cpp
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

if(UNIX)
    find_program(WORKSHOP_CLANG clang)
    find_program(WORKSHOP_DLLTOOL llvm-dlltool)
    find_program(WORKSHOP_LINK lld-link)
    if(WORKSHOP_CLANG AND WORKSHOP_DLLTOOL AND WORKSHOP_LINK AND
       CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
        set(geometry_dir "${CMAKE_CURRENT_BINARY_DIR}/workshop_geometry")
        file(MAKE_DIRECTORY "${geometry_dir}")
        file(WRITE "${geometry_dir}/kernel32.def" "LIBRARY kernel32.dll\nEXPORTS\nGetStdHandle\nWriteFile\nReadFile\nCreateFileW\nCloseHandle\nGetFileSize\nGetEnvironmentVariableW\nSetDllDirectoryW\nLoadLibraryW\nGetProcAddress\nExitProcess\n")
        set(geometry_runner "${CMAKE_CURRENT_SOURCE_DIR}/../target/release/workshop_geometry.exe")
        set(geometry_source "${CMAKE_CURRENT_SOURCE_DIR}/../native/workshop_geometry.c")
        add_custom_command(OUTPUT "${geometry_runner}"
            COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_CURRENT_SOURCE_DIR}/../target/release"
            COMMAND "${WORKSHOP_DLLTOOL}" -m i386:x86-64 -d kernel32.def -l kernel32.lib
            COMMAND "${WORKSHOP_CLANG}" --target=x86_64-windows-msvc -O2 -fno-stack-protector
                -fno-builtin -Wall -Wextra -c "${geometry_source}" -o geometry.obj
            COMMAND "${WORKSHOP_LINK}" /entry:start /subsystem:console /nodefaultlib
                "/out:${geometry_runner}" geometry.obj kernel32.lib
            DEPENDS "${geometry_source}" CMakeLists.txt
            WORKING_DIRECTORY "${geometry_dir}"
            VERBATIM)
        add_custom_target(WorkshopGeometry DEPENDS "${geometry_runner}")
        add_dependencies(NCSlicer WorkshopGeometry)
    endif()
    # Existing launch shortcuts should open the current GUI too.
    add_custom_command(TARGET NCSlicer POST_BUILD
        BYPRODUCTS "${CMAKE_CURRENT_SOURCE_DIR}/../target/release/anycubic-viewer"
        COMMAND "${CMAKE_COMMAND}" -E create_symlink
            "$<TARGET_FILE_NAME:NCSlicer>" "$<TARGET_FILE_DIR:NCSlicer>/anycubic-viewer.new"
        COMMAND "${CMAKE_COMMAND}" -E rename
            "$<TARGET_FILE_DIR:NCSlicer>/anycubic-viewer.new" "$<TARGET_FILE_DIR:NCSlicer>/anycubic-viewer"
        VERBATIM)
endif()
