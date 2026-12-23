cmake_minimum_required(VERSION 3.10...3.30)
project(movutl C CXX)

# ビルド種別が未指定でも最適化する(-O0だとプレビューがリアルタイムにならない)。assertはNDEBUG未定義のまま残る
if(NOT CMAKE_BUILD_TYPE AND NOT MSVC)
  add_compile_options(-O2)
endif()

option(BUILD_DOC "Build documentation" OFF)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/config.cmake)

if(BUILD_DOC)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/doxygen.cmake)
endif()

set(MOVUTL_ROOT_DIR ${CMAKE_CURRENT_SOURCE_DIR})
add_subdirectory(${MOVUTL_ROOT_DIR}/ext/nanobind)
add_subdirectory(movutl)

option(MOVUTL_BUILD_PLUGINS "外部プラグインをビルド" ON)
if(MOVUTL_BUILD_PLUGINS)
  add_subdirectory(plugins)
endif()

# AviUtl互換.anmスクリプト(Config::aviutl_script_pathsのデフォルト値"plugins/scripts"が実行時cwd相対で参照する)をビルドディレクトリへコピーする
file(COPY ${MOVUTL_ROOT_DIR}/plugins/scripts DESTINATION ${CMAKE_BINARY_DIR}/plugins)

include_directories(${MOVUTL_INCLUDES} ${MOVUTL_ROOT_DIR}/ext/doctest)
enable_testing() # ctestがルートbuildからテストを拾えるようトップレベルで有効化する
add_subdirectory(tests)
add_subdirectory(examples)
add_subdirectory(pygen)

add_executable(movutl_main ${CMAKE_CURRENT_SOURCE_DIR}/lancher/main.cpp)
# 外部プラグイン(.mso)と型情報(prop_info_of<T>)の実体を共有するためにシンボルを公開する。無いとパラメータの型が一致せず欄が出ない
set_target_properties(movutl_main PROPERTIES ENABLE_EXPORTS ON)
target_link_libraries(movutl_main mucore)

