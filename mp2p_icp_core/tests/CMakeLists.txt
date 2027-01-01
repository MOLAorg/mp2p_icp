# ------------------------------------------------------------------------------
#        Multi primitive-to-primitive (MP2P) ICP C++ library
#
# Copyright (C) 2018-2020, Jose Luis Blanco-Claraco, contributors (AUTHORS.md)
# All rights reserved.
# Released under BSD 3-Clause License. See COPYING.
# ------------------------------------------------------------------------------

include_directories(".") # for "test-common.h"

find_package(mola_test_datasets QUIET)

# ---------------------------------------------------------------------------
# Usage: mp2p_add_test(foo) to define a test named "test_mp2p_icp_foo"
#   from "test-foo.cpp". Additional extra .cpp files can be added as argv
#   Example with EXTRA_LIBS:
#     mp2p_add_test(mp2p_example_test EXTRA_LIBS some_extra_lib)
# ---------------------------------------------------------------------------
function(mp2p_add_test NAME)
  set(options)
  set(oneValueArgs EXTRA_LIBS)
  set(multiValueArgs)
  cmake_parse_arguments(MP2P_ADD_TEST "${options}" "${oneValueArgs}" "${multiValueArgs}" ${ARGN})


  mola_add_test(
    TARGET  test-${NAME}
    SOURCES test-${NAME}.cpp ${MP2P_ADD_TEST_UNPARSED_ARGUMENTS}
    LINK_LIBRARIES
    mp2p_icp
    ${MP2P_ADD_TEST_EXTRA_LIBS}
  )
  target_compile_definitions(test-${NAME}
    PRIVATE
    MP2P_DATASET_DIR="${mp2p_icp_core_SOURCE_DIR}/demos/")
  if (mola_test_datasets_FOUND)
      target_compile_definitions(test-${NAME}
          PRIVATE
          MOLA_TEST_DATASET_DIR="${mola_test_datasets_DIR}/../datasets/")
      #message(STATUS "mola_test_datasets_DIR: ${mola_test_datasets_DIR}")
  endif()
endfunction()


if (mola_imu_preintegration_FOUND)
mp2p_add_test(mp2p_deskew EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_deskew_empty_buffer EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_deskew_partial_sweep EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_deskew_twist_vs_buffer EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_deskew_fields EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_deskew_shared_stamps EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_deskew_trajectory_lookup EXTRA_LIBS mola::mola_imu_preintegration)
endif()

#mp2p_add_test(mp2p_matcher_pt2pl)  # TODO: This now requires a NP metric map to run the test
mp2p_add_test(georef-yaml)
mp2p_add_test(mp2p_cov2cov)
mp2p_add_test(mp2p_covariance_conventions)
mp2p_add_test(mp2p_covariance_analytic)
mp2p_add_test(mp2p_gn_tangent_jacobians)
mp2p_add_test(mp2p_cov_features)
mp2p_add_test(mp2p_learned_covariance)
mp2p_add_test(mp2p_increment_covariance)
target_compile_definitions(test-mp2p_increment_covariance PRIVATE MP2P_SOURCE_DIR="${mp2p_icp_core_SOURCE_DIR}")
mp2p_add_test(mp2p_icp_save_iteration_details)
if (TBB_FOUND AND MP2PICP_USE_TBB)
  target_compile_definitions(test-mp2p_icp_save_iteration_details PRIVATE MP2P_HAS_TBB)
  target_link_libraries(test-mp2p_icp_save_iteration_details TBB::tbb)
endif()
mp2p_add_test(mp2p_icp_iteration_hook)
mp2p_add_test(mp2p_point_weight_by_range)
mp2p_add_test(mp2p_point_weight_by_incidence)
mp2p_add_test(mp2p_error_terms_jacobians)
mp2p_add_test(mp2p_estimate_points_eigen)
mp2p_add_test(mp2p_georef_yaml)
mp2p_add_test(mp2p_yaml_variables)
mp2p_add_test(mp2p_icp_algos)
mp2p_add_test(mp2p_LogRecord)
mp2p_add_test(mp2p_map_serialization)
mp2p_add_test(mp2p_metricmap_merge)
mp2p_add_test(mp2p_matcher_adaptive)
mp2p_add_test(mp2p_matchers_invalid_points)
mp2p_add_test(mp2p_matcher_ndt_blend)
mp2p_add_test(mp2p_matcher_voxel_cell)
mp2p_add_test(mp2p_matcher_knn_plane)
mp2p_add_test(mp2p_matcher_points_blend)
mp2p_add_test(mp2p_matcher_pt2ln)
mp2p_add_test(mp2p_matcher_pt2pt_parameterizable)
mp2p_add_test(mp2p_matcher_pt2pt)
mp2p_add_test(mp2p_optimal_tf_algos)
mp2p_add_test(mp2p_pt2ln_pl_to_pt2pt)
mp2p_add_test(mp2p_optimize_cov2cov)
mp2p_add_test(mp2p_optimize_cov2cov_with_prior)
mp2p_add_test(mp2p_censi3d_covariance)
mp2p_add_test(mp2p_pipeline_from_yaml)
mp2p_add_test(mp2p_append_points EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_optimize_pt2ln)
mp2p_add_test(mp2p_optimize_pt2pl)
mp2p_add_test(mp2p_optimize_with_prior)
mp2p_add_test(mp2p_optimize_prior_referenced_kernel)
mp2p_add_test(mp2p_robust_kernel_scale)

# The solver and the covariance must give the same bits regardless of how TBB partitions the
# pairing ranges, so this one drives the worker count itself and therefore
# links TBB directly (the library links it privately).
mp2p_add_test(mp2p_solver_determinism)
if (TBB_FOUND AND MP2PICP_USE_TBB)
  target_compile_definitions(test-mp2p_solver_determinism PRIVATE MP2P_HAS_TBB)
  target_link_libraries(test-mp2p_solver_determinism TBB::tbb)
endif()
mp2p_add_test(mp2p_point_cloud_export)
# Runs the export tools (skipped, exit code 77, if apps are not built):
mp2p_add_test(mp2p_export_tools_fields)
target_compile_definitions(test-mp2p_export_tools_fields PRIVATE
  MM2TXT_PATH="$<$<TARGET_EXISTS:mm2txt>:$<TARGET_FILE:mm2txt>>"
  MM2PLY_PATH="$<$<TARGET_EXISTS:mm2ply>:$<TARGET_FILE:mm2ply>>"
  MM2LAS_PATH="$<$<TARGET_EXISTS:mm2las>:$<TARGET_FILE:mm2las>>")
set_tests_properties(run_test-mp2p_export_tools_fields PROPERTIES SKIP_RETURN_CODE 77)
mp2p_add_test(mp2p_Pairings)
mp2p_add_test(mp2p_PairWeights)
mp2p_add_test(mp2p_quality_reproject_ranges)
mp2p_add_test(mp2p_viz_non_finite_points)
mp2p_add_test(mp2p_WeightParameters)

mp2p_add_test(mp2p_class_factory EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_estimate_up_from_normals EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_graph_partition EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_keyframe_metadata)
mp2p_add_test(mp2p_level_by_place EXTRA_LIBS mp2p_icp_filters)
if(TBB_FOUND AND MP2PICP_USE_TBB)
  target_link_libraries(test-mp2p_level_by_place TBB::tbb)
  target_compile_definitions(test-mp2p_level_by_place PRIVATE MP2P_TEST_HAS_TBB)
endif()
# Runs the sm-cli binary (skipped, exit code 77, if apps are not built):
mp2p_add_test(mp2p_sm_cli_level_walls_guard EXTRA_LIBS mp2p_icp_filters)
target_compile_definitions(test-mp2p_sm_cli_level_walls_guard
  PRIVATE SM_CLI_PATH="$<$<TARGET_EXISTS:sm-cli>:$<TARGET_FILE:sm-cli>>")
set_tests_properties(run_test-mp2p_sm_cli_level_walls_guard PROPERTIES SKIP_RETURN_CODE 77)
mp2p_add_test(mp2p_sm_cli_level_walls_tum EXTRA_LIBS mp2p_icp_filters)
target_compile_definitions(test-mp2p_sm_cli_level_walls_tum
  PRIVATE SM_CLI_PATH="$<$<TARGET_EXISTS:sm-cli>:$<TARGET_FILE:sm-cli>>")
set_tests_properties(run_test-mp2p_sm_cli_level_walls_tum PROPERTIES SKIP_RETURN_CODE 77)
mp2p_add_test(mp2p_sm_cli_level_walls_by_submap EXTRA_LIBS mp2p_icp_filters)
target_compile_definitions(test-mp2p_sm_cli_level_walls_by_submap
  PRIVATE SM_CLI_PATH="$<$<TARGET_EXISTS:sm-cli>:$<TARGET_FILE:sm-cli>>")
set_tests_properties(run_test-mp2p_sm_cli_level_walls_by_submap PROPERTIES SKIP_RETURN_CODE 77)
mp2p_add_test(mp2p_sm_cli_join EXTRA_LIBS mp2p_icp_filters)
target_compile_definitions(test-mp2p_sm_cli_join
  PRIVATE SM_CLI_PATH="$<$<TARGET_EXISTS:sm-cli>:$<TARGET_FILE:sm-cli>>")
set_tests_properties(run_test-mp2p_sm_cli_join PROPERTIES SKIP_RETURN_CODE 77)
mp2p_add_test(mp2p_FilterAbsoluteTimestamp EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterAdjustTimestamps EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterByExpression EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterByIntensity EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterByRange EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterByRing EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterClear EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterCurvature EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterPlanePatches EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterDecimate EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterDecimateAdaptive EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterDecimateRangeAdaptive EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterDecimateVoxels EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterDecimate_vs_reference EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterDeskew_in_place EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_RotatingIndexDecimation EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterEdgesPlanes EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterFartherPointSampling EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterMerge EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterMerge_view EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterNormals EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterPointCovariances EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterNormalizeIntensity EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterInsertPoint EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_filters_append_to_input EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_decimate_voxels_several_inputs EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterPoleDetector EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterPolygon2D EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterRangeBiasCorrection EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterBeamCorrection EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterRemovePointCloudField EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterSetPointCloudField EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterRenameLayer EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_GeneratorEdgesFromRangeImage EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_Filters EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterMLS EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterSOR EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterTransformPointCloud EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterTraversability EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_FilterVoxelSOR EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_voxel_average_alloc_failure EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_voxel_grid_indexing EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_VoxelNumbering EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_generator EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(mp2p_PointCloudRobustRange EXTRA_LIBS mp2p_icp_filters)

# Also checks that the result does not depend on the number of TBB workers,
# so it links TBB directly (the library links it privately).
mp2p_add_test(mp2p_plane_segmentation EXTRA_LIBS mp2p_icp_filters)
if (TBB_FOUND AND MP2PICP_USE_TBB)
  target_compile_definitions(test-mp2p_plane_segmentation PRIVATE MP2P_HAS_TBB)
  target_link_libraries(test-mp2p_plane_segmentation TBB::tbb)
endif()
mp2p_add_test(mp2p_generator_view_vector EXTRA_LIBS mp2p_icp_filters)
if(NOT MSVC)
  # The expected values are rounded as those of the library:
  set_property(SOURCE test-mp2p_generator_view_vector.cpp
    APPEND PROPERTY COMPILE_OPTIONS "-ffp-contract=off")
endif()
mp2p_add_test(sm2mm_georef EXTRA_LIBS mp2p_icp_filters)
mp2p_add_test(sm2mm_imu_obs EXTRA_LIBS mp2p_icp_filters)


if (mola_test_datasets_FOUND)
  mp2p_add_test(mp2p_quality_voxels)
endif()

# Optional end-to-end GICP pipeline benchmark. Requires mola_metric_maps
# (for the mola::KeyframePointCloudMap class used by the GICP pipeline).
find_package(mola_metric_maps QUIET)
if (mola_metric_maps_FOUND)
  mp2p_add_test(mp2p_gicp_pipeline_benchmark EXTRA_LIBS mp2p_icp_filters)
  target_link_libraries(test-mp2p_gicp_pipeline_benchmark mola::mola_metric_maps)
else()
  message(STATUS
    "mola_metric_maps not found: skipping test "
    "'test-mp2p_gicp_pipeline_benchmark'.")
endif()
