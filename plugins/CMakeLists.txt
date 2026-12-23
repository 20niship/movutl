add_subdirectory(video_reader)
add_subdirectory(image_reader)
add_subdirectory(export_png)
add_subdirectory(export_video)
add_subdirectory(export_audio)
add_subdirectory(brush_sample)

# エフェクトプラグイン: plugins/fx_*/ の*.cppを1ディレクトリ=1モジュールでビルドする(fx_commonは共通ヘッダと計測ツール)
find_package(OpenMP)
file(GLOB FX_DIRS CONFIGURE_DEPENDS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/fx_*)
foreach(dir ${FX_DIRS})
  if(dir STREQUAL "fx_common")
    continue()
  endif()
  file(GLOB FX_SRC CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/${dir}/*.cpp)
  if(NOT FX_SRC)
    continue()
  endif()
  add_library(${dir} MODULE ${FX_SRC} ${MOVUTL_ROOT_DIR}/ext/loguru/loguru.cpp)
  target_include_directories(${dir} PRIVATE ${MOVUTL_INCLUDES})
  target_link_libraries(${dir} PRIVATE mucore ${CMAKE_DL_LIBS})
  if(OpenMP_CXX_FOUND)
    target_link_libraries(${dir} PRIVATE OpenMP::OpenMP_CXX)
  endif()
  set_target_properties(${dir} PROPERTIES
    PREFIX ""
    SUFFIX ".mso"
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/plugins
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/plugins
  )
endforeach()

add_executable(fxbench ${CMAKE_CURRENT_SOURCE_DIR}/fx_common/fxbench.cpp)
target_include_directories(fxbench PRIVATE ${MOVUTL_INCLUDES})
target_link_libraries(fxbench PRIVATE mucore ${CMAKE_DL_LIBS})
set_target_properties(fxbench PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
