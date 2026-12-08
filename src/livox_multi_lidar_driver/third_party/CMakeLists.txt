# Build the pinned libraries as private targets. / 将内置版本编译为功能包私有的静态库。
set(sdk_dir "${CMAKE_CURRENT_SOURCE_DIR}/Livox-SDK2")
set(sdk_core "${sdk_dir}/sdk_core")
# Use the Linux source groups from SDK2 v1.3.1. / 使用 SDK2 v1.3.1 的 Linux 源码。
file(GLOB sdk_sources
  "${sdk_core}/*.cpp"
  "${sdk_core}/base/*.cpp"
  "${sdk_core}/base/multiple_io/*.cpp"
  "${sdk_core}/base/network/unix/*.cpp"
  "${sdk_core}/base/wake_up/unix/*.cpp"
  "${sdk_core}/comm/*.cpp"
  "${sdk_core}/command_handler/*.cpp"
  "${sdk_core}/data_handler/*.cpp"
  "${sdk_core}/debug_point_cloud_handler/*.cpp"
  "${sdk_core}/logger_handler/*.cpp"
  "${sdk_core}/upgrade/*.cpp")
add_library(${PROJECT_NAME}_livox_sdk2 STATIC ${sdk_sources} "${sdk_dir}/3rdparty/FastCRC/FastCRCsw.cpp")
set_target_properties(${PROJECT_NAME}_livox_sdk2 PROPERTIES CXX_STANDARD 11 CXX_EXTENSIONS ON)
target_include_directories(${PROJECT_NAME}_livox_sdk2 SYSTEM
  PUBLIC "${sdk_dir}/include"
  PRIVATE "${sdk_core}" "${sdk_dir}/3rdparty" "${sdk_dir}/3rdparty/spdlog")
target_link_libraries(${PROJECT_NAME}_livox_sdk2 PRIVATE Threads::Threads)

set(yaml_dir "${CMAKE_CURRENT_SOURCE_DIR}/yaml-cpp")
file(GLOB yaml_sources "${yaml_dir}/src/*.cpp" "${yaml_dir}/src/contrib/*.cpp")
add_library(${PROJECT_NAME}_yaml_cpp STATIC ${yaml_sources})
target_include_directories(${PROJECT_NAME}_yaml_cpp SYSTEM PUBLIC "${yaml_dir}/include")
target_include_directories(${PROJECT_NAME}_yaml_cpp PRIVATE "${yaml_dir}/src")
target_compile_definitions(${PROJECT_NAME}_yaml_cpp PUBLIC YAML_CPP_STATIC_DEFINE)

set(json_dir "${CMAKE_CURRENT_SOURCE_DIR}/jsoncpp")
add_library(${PROJECT_NAME}_jsoncpp STATIC
  "${json_dir}/src/lib_json/json_reader.cpp"
  "${json_dir}/src/lib_json/json_value.cpp"
  "${json_dir}/src/lib_json/json_writer.cpp")
target_include_directories(${PROJECT_NAME}_jsoncpp SYSTEM PUBLIC "${json_dir}/include")

# Ship third-party notices with the node. / 安装节点时一并安装依赖许可证。
foreach(notice IN ITEMS
    README.md
    Livox-SDK2/LICENSE.txt
    Livox-SDK2/3rdparty/FastCRC/LICENSE.md
    Livox-SDK2/3rdparty/rapidjson/license.txt
    Livox-SDK2/3rdparty/spdlog/LICENSE
    Livox-SDK2/3rdparty/spdlog/spdlog/fmt/bundled/LICENSE.rst
    yaml-cpp/LICENSE
    jsoncpp/LICENSE)
  get_filename_component(notice_dir "${notice}" DIRECTORY)
  install(FILES "${notice}" DESTINATION "${CATKIN_PACKAGE_SHARE_DESTINATION}/third_party/${notice_dir}")
endforeach()
