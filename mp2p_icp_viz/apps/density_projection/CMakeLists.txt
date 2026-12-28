# Projection of point clouds into 2D density images, used by both mm-viewer and
# mm-render. Internal build detail only: not installed or exported.
project(density_projection LANGUAGES CXX)

add_library(${PROJECT_NAME} STATIC
  src/DensityProjection.cpp
  include/density_projection/DensityProjection.h
)

target_include_directories(${PROJECT_NAME} PUBLIC include)

target_link_libraries(${PROJECT_NAME} PUBLIC mola::mp2p_icp_map Threads::Threads)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
