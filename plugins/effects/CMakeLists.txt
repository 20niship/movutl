# エフェクトプラグイン。effects/<系統>/<分類>/ の*.cppを1ディレクトリ=1モジュール(fx_<分類>.mso)としてビルドする。
# 系統: adjust(色/ぼかし/キー) spatial(変形/パーティクル) draw(スタイライズ/生成) motion(切り替え/アニメーション)
# common/ は共通ヘッダ(fx_kit.hpp)と計測ツール(fxbench)、sample/ は書き方の見本
find_package(OpenMP)
file(GLOB FX_DIRS CONFIGURE_DEPENDS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/sample ${CMAKE_CURRENT_SOURCE_DIR}/*/*)
foreach(dir ${FX_DIRS})
  file(GLOB_RECURSE FX_SRC CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/${dir}/*.cpp)
  if(NOT FX_SRC OR dir MATCHES "^common/")
    continue()
  endif()
  get_filename_component(leaf ${dir} NAME)
  set(target fx_${leaf})
  add_library(${target} MODULE ${FX_SRC} ${MOVUTL_ROOT_DIR}/ext/loguru/loguru.cpp)
  target_include_directories(${target} PRIVATE ${MOVUTL_INCLUDES} ${CMAKE_CURRENT_SOURCE_DIR}/common)
  target_link_libraries(${target} PRIVATE mucore ${CMAKE_DL_LIBS})
  if(OpenMP_CXX_FOUND)
    target_link_libraries(${target} PRIVATE OpenMP::OpenMP_CXX)
  endif()
  set_target_properties(${target} PROPERTIES
    PREFIX ""
    SUFFIX ".mso"
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/plugins
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/plugins
  )
endforeach()

add_executable(fxbench ${CMAKE_CURRENT_SOURCE_DIR}/common/fxbench.cpp)
target_include_directories(fxbench PRIVATE ${MOVUTL_INCLUDES})
target_link_libraries(fxbench PRIVATE mucore ${CMAKE_DL_LIBS})
# プラグインと型情報の実体を共有するためにシンボルを公開する
set_target_properties(fxbench PROPERTIES ENABLE_EXPORTS ON RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
