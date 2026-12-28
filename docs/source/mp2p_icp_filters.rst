.. _mp2p_icp_filters:

.. title is in mola/docs rst file

Point cloud **Filters** in ``mp2p_icp`` are used to modify or extract part of the information from an input point cloud.
This can involve tasks like removing noise, downsampling, segmenting points into different layers based on properties
(like intensity or curvature), or adjusting per-point attributes (like timestamps or intensity).
All filters inherit from :cpp:class:`mp2p_icp_filters::FilterBase` and can be configured either programmatically
or via a YAML file using the **filter pipeline** API, e.g.
:cpp:class:`mp2p_icp_filters::filter_pipeline_from_yaml()`
or :cpp:class:`mp2p_icp_filters::filter_pipeline_from_yaml_file()`.

**Common parameters** (available on every filter):

* **name** (:cpp:type:`std::string`, optional): A custom name for the filter, used in log output and profiler entries.

* **enabled** (``bool``, default: ``true``): When ``false``, the filter is silently skipped in
  :cpp:func:`mp2p_icp_filters::apply_filter_pipeline`. Accepts ``true``/``false`` YAML booleans and
  string values ``"1"``/``"0"`` (so that ``mola_yaml`` ``${ENV_VAR|1}`` expressions work transparently
  for environment-based toggling):

  .. code-block:: yaml

      # Export MOLA_RANGE_ADAPTIVE_FILTER=1 in the shell to activate the new filter and
      # deactivate the old one. Default (unset): old uniform filter is active.
      filters:
        - class_name: mp2p_icp_filters::FilterDecimateRangeAdaptive
          params:
            enabled: '${MOLA_RANGE_ADAPTIVE_FILTER|0}'  # off by default; set to "1" to enable
            input_pointcloud_layer: 'raw'
            output_pointcloud_layer: 'decimated'
            bin_width: 1.0
            min_voxel_size: 0.05
            max_voxel_size: 2.0

        - class_name: mp2p_icp_filters::FilterDecimateVoxels
          params:
            enabled: '$(test "${MOLA_RANGE_ADAPTIVE_FILTER:-0}" = "1" && echo 0 || echo 1)'
            input_pointcloud_layer: 'raw'
            output_pointcloud_layer: 'decimated'
            voxel_filter_resolution: 0.2
            decimate_method: 'DecimateMethod::VoxelAverage'

.. note::

    👉 There is an `online graphical editor for sm2mm pipelines <https://molaorg.github.io/pipelines-editor/>`_


____________________________________________

.. contents:: Available filters
   :depth: 1
   :local:
   :backlinks: none

____________________________________________

|

Filter: `FilterAbsoluteTimestamp`
----------------------------------

**Description**: Creates a new per-point channel containing absolute UNIX timestamps.
This filter reads the relative timestamp channel ``t`` (float) from each point and adds the reference "zero time" of the cloud (retrieved from the attached processing context's velocity buffer) to compute an absolute UNIX timestamp for every point.
The absolute timestamps are stored in a new double-precision field (default name: ``timestamp_abs``).

**Parameters**:

* **pointcloud\_layer** (:cpp:type:`std::string`, default: `raw`): The point cloud layer to process (it's both input and output).

* **output\_field\_name** (:cpp:type:`std::string`, default: `timestamp_abs`): The name of the new output field where absolute timestamps will be stored (type ``double``).

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterAbsoluteTimestamp
        params:
          pointcloud_layer: 'raw'
          output_field_name: 'timestamp_abs'

|

---

Filter: `FilterAdjustTimestamps`
--------------------------------

**Description**: Modifies the per-point timestamps of a map layer according to a set of criteria.

**Parameters**:

* **pointcloud\_layer** (:cpp:type:`std::string`): The name of the point cloud layer to process.

* **silently\_ignore\_no\_timestamps** (``bool``, required): If `true`, no exception is thrown if the input layer does not contain timestamps;
  an empty output is produced instead.

* **time\_offset** (``double``, default: `0.0`): A time offset [s] added on top of the adjustment.
  When merging clouds from several sensors, set it to this cloud's timestamp minus the common
  reference timestamp (e.g. that of the first sensor), so all points share one time reference.
  This requires the clouds to share the same earliest (`EarliestIsZero`) or middle (`MiddleIsZero`)
  raw per-point time, e.g. sensors with the same scan rate.
  With `Normalize`, the offset is scaled by :math:`1/\mathrm{span}` like the timestamps.

* **method** (:cpp:enum:`TimestampAdjustMethod`, required): The criterion for adjusting timestamps:

  * **EarliestIsZero**: Adjusts such that the earliest timestamp is 0. Successive ones represent real elapsed seconds.
  * **MiddleIsZero**: Adjusts such that the middle timestamp is 0. The rest are positive/negative elapsed seconds.
  * **Normalize**: Normalizes all timestamps to the range :math:`[0, 1]`. These are not elapsed seconds
    and the reference time is not modified, so do not use them for deskewing or with `FilterAbsoluteTimestamp`.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterAdjustTimestamps
        params:
          pointcloud_layer: 'raw'
          silently_ignore_no_timestamps: true
          method: 'MiddleIsZero'

|

---

Filter: `FilterBeamCorrection`
------------------------------

**Description**: Corrects, in place, the points of a spinning LiDAR with a per-ring table of intrinsic corrections (e.g. the
result of a calibration). Where :cpp:class:`FilterRangeBiasCorrection` moves points along a surface normal by one model shared by all
beams, this filter corrects each beam (ring) on its own ray and needs no normals.

Each point of ring :math:`k` is read, in the sensor frame, as a ray from its beam origin :math:`o` with range :math:`\rho`,
elevation :math:`e` and azimuth :math:`a`, and replaced by

.. math::

    p' = o + v_k \hat{z} + h_k \hat{n}(a') + ((1 + s_k) \rho + r_k) \, \mathrm{dir}(e + \delta e_k, a'), \quad a' = a + \delta a_k

with :math:`\hat{n}(a) = (-\sin a, \cos a, 0)`. Per ring, the corrections to add to the raw values (true minus reported) are
``d_elevation_deg``, ``d_azimuth_deg``, ``d_range_m`` (the 3-parameter model) and, optionally, ``d_range_scale``,
``d_vertical_m`` and ``d_horizontal_m`` (the 6-parameter model). Missing values are zero, and points of rings without a row are
left untouched. The beam origin is the sensor origin unless ``beam_origin_m`` gives the radius of an Ouster-style beam origin
circle, :math:`o = b (\cos\theta, \sin\theta, 0)` at encoder angle :math:`\theta`.

The table is given inline (``beams``) or in a YAML file (``beams_file``): either a file with a top-level ``beams`` sequence, or
a calibration file whose ``sensors.<sensor>.intrinsics`` hold ``beams`` (and optionally ``beam_origin_m`` and
``beam_azimuth_offset_deg``), as written by a sensor calibration. Each row is a map:

.. code-block:: yaml

    beams:
      - {ring: 0, d_elevation_deg: 0.012, d_azimuth_deg: -0.004, d_range_m: 0.006}
      - {ring: 1, d_elevation_deg: -0.031, d_azimuth_deg: 0.002, d_range_m: -0.011,
         d_range_scale: 0.0002, d_vertical_m: 0.001, d_horizontal_m: -0.002}

**Parameters**:

* **pointcloud\_layer** (:cpp:type:`std::string`): The point cloud layer to correct, in place. It must have a per-point ring field.

* **ring\_field** (:cpp:type:`std::string`, default: `ring`): Name of the per-point ring field (``uint16`` or ``float``).

* **sensor\_pose** (``[x, y, z, yaw, pitch, roll]``, meters and radians, default: identity): Pose of the LiDAR in the frame of the cloud. Each entry can be an expression of the pipeline variables.

* **beams** (sequence of maps): The per-ring table, inline. Exactly one of ``beams`` and ``beams_file`` must be given.

* **beams\_file** (:cpp:type:`std::string`): A YAML file with the table, as described above.

* **sensor** (:cpp:type:`std::string`, optional): With a calibration file, the sensor whose table to use (default: the only one with a table).

* **beam\_origin\_m** (``double``, default: `0`): Radius of the beam origin circle [m]; 0 for a single origin.

* **beam\_azimuth\_offsets\_deg** (``double[]``, optional): Nominal azimuth of each ring minus the encoder angle [deg], used with ``beam_origin_m``.

* **min\_range** (``double``, default: `0.01`): Points closer than this to their beam origin are left untouched [m].

View vectors (``view_x``, ``view_y``, ``view_z`` point fields), if present, are recomputed for the corrected points (unit vectors towards the sensor origin).

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterBeamCorrection
        params:
          pointcloud_layer: 'raw'
          sensor_pose: [0.0, 0.0, 0.30, 0.0, 0.0, 0.0]
          beams_file: 'calibration.yaml'
          sensor: 'lidar0'

|

---

Filter: `FilterBoundingBox`
---------------------------

**Description**: Splits a point cloud into points **inside** and **outside** a given 3D bounding box.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`, default: `raw`): The input point cloud layer name.

* **inside\_pointcloud\_layer** (:cpp:type:`std::string`, optional): The output layer name for points **INSIDE** the bounding box. If empty, these points are discarded.

* **outside\_pointcloud\_layer** (:cpp:type:`std::string`, optional): The output layer name for points **OUTSIDE** the bounding box. If empty, these points are discarded.

* **bounding\_box\_min** (``float[3]``): The :math:`(x, y, z)` coordinates of the minimum corner of the bounding box (e.g., `[-10, -10, -5]`).
  Can use robocentric variables (e.g., `robot_x`).

* **bounding\_box\_max** (``float[3]``): The :math:`(x, y, z)` coordinates of the maximum corner of the bounding box (e.g., `[10, 10, 5]`).
  Can use robocentric variables.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterBoundingBox
        params:
          input_pointcloud_layer: 'raw'
          inside_pointcloud_layer: 'close_points'
          bounding_box_min: [ -10, -10, -1 ]
          bounding_box_max: [ 10, 10, 5 ]

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_bounding_box_example.png
   :alt: Screenshot showing point cloud before and after applying FilterBoundingBox

|

---

Filter: `FilterByExpression`
----------------------------

**Description**: Evaluates a mathematical or logical expression for each point, and moves the points
for which it is positive to one output layer, and the rest to another one. Expressions use the
`ExprTk <https://github.com/ArashPartow/exprtk>`_ syntax, and may use as variables the coordinates
``x``, ``y``, ``z`` and any other point field of the input cloud (e.g. ``intensity``, ``ring``).

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`): The input point cloud layer name.

* **expression** (:cpp:type:`std::string`): The expression to evaluate per point, e.g. ``"ring > 10"``
  or ``"x^2 + y^2 < 4.0"``.

* **output\_layer\_passed** (:cpp:type:`std::string`, optional): Output layer for points where the expression is :math:`> 0`.

* **output\_layer\_not\_passed** (:cpp:type:`std::string`, optional): Output layer for points where the expression is :math:`\leq 0`.

At least one of the two output layers must be given.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterByExpression
        params:
          input_pointcloud_layer: 'raw'
          expression: 'x^2 + y^2 < 25.0 and intensity > 0.2'
          output_layer_passed: 'near_bright'

|

---

Filter: `FilterByIntensity`
---------------------------

**Description**: Thresholds an input cloud by its intensity values, segmenting points into low, mid, and high intensity layers.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`): The input point cloud layer name.

* **output\_layer\_low\_intensity** (:cpp:type:`std::string`, optional): Output layer for points with :math:`\text{intensity} < \text{low\_threshold}`.

* **output\_layer\_high\_intensity** (:cpp:type:`std::string`, optional): Output layer for points with :math:`\text{intensity} > \text{high\_threshold}`.

* **output\_layer\_mid\_intensity** (:cpp:type:`std::string`, optional): Output layer for points with :math:`\text{intensity} \in [\text{low\_threshold}, \text{high\_threshold}]`.

* **low\_threshold** (``float``, required): The minimum intensity value for the 'mid' range, in the units of the
  ``intensity`` field (raw sensor units, or [0,1] after ``FilterNormalizeIntensity``).

* **high\_threshold** (``float``, required): The maximum intensity value for the 'mid' range.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterByIntensity
        params:
          input_pointcloud_layer: 'raw'
          output_layer_high_intensity: 'high_i'
          low_threshold: 0.1
          high_threshold: 0.9

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_by_intensity_example.png
   :alt: Screenshot showing point cloud before and after applying FilterByIntensity

|

---

Filter: `FilterByRange`
-----------------------

**Description**: Filters points based on their range (distance) from a specified center point (default is the origin :math:`(0, 0, 0)`).

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`, default: `raw`): The input point cloud layer name.

* **output\_layer\_between** (:cpp:type:`std::string`, optional): Output layer for points **within** the :math:`[\text{range\_min}, \text{range\_max}]` distance range.

* **output\_layer\_outside** (:cpp:type:`std::string`, optional): Output layer for points **outside** the :math:`[\text{range\_min}, \text{range\_max}]` distance range.

* **range\_min** (``float``, default: `3.0`): The minimum distance threshold.

* **range\_max** (``float``, default: `90.0`): The maximum distance threshold.

* **center** (``float[3]``, default: `[0, 0, 0]`): The center point from which ranges are measured.
  Can use robot pose variables (e.g., `robot_x`).

* **metric\_l\_infinity** (``bool``, default: `false`): If `true`, the L-infinity norm (maximum component) is used for distance calculation, which is more efficient than the default L2 Euclidean norm.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterByRange
        params:
          input_pointcloud_layer: 'raw'
          output_layer_between: 'valid_range'
          range_min: 3.0
          range_max: 90.0

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_by_range_example.png
   :alt: Screenshot showing point cloud before and after applying FilterByRange

|

---

Filter: `FilterByRing`
----------------------

**Description**: Keeps only a given subset of an input cloud based on the LiDAR "ring\_id" (assuming the point cloud has ring data).

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`): The input point cloud layer name.

* **output\_layer\_selected** (:cpp:type:`std::string`, optional): Output layer for points whose ring ID is in :cpp:member:`selected_ring_ids`.

* **output\_layer\_non\_selected** (:cpp:type:`std::string`, optional): Output layer for points whose ring ID is **NOT** in :cpp:member:`selected_ring_ids`.

* **selected\_ring\_ids** (``std::set<int>``): A list of ring IDs to keep/select (e.g., `[0, 1, 5, 6]`).

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterByRing
        params:
          input_pointcloud_layer: 'raw'
          output_layer_selected: 'ground_rings'
          selected_ring_ids: [ 0, 1, 15, 16 ]

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_by_ring_example.png
   :alt: Screenshot showing point cloud before and after applying FilterByRing

|

---

Filter: `FilterClear`
----------------------

**Description**: Clears (empties) a given metric map layer by calling its virtual ``clear()`` method.

This filter removes all points/features from a metric map layer while keeping the layer itself in the ``metric_map_t`` structure. After clearing, the layer exists but contains no data, and can be refilled with new points.

This is useful for:
- Resetting a layer to an empty state during processing pipelines
- Clearing temporary or intermediate layers before reuse
- Managing memory by removing data while maintaining layer structure

**Parameters**:

* **target_layer** (:cpp:type:`std::string`, required): The name of the metric map layer to clear.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterClear
        params:
          target_layer: 'observation'

|

---

Filter: `FilterCurvature`
-------------------------

**Description**: Classifies a **sorted** input point cloud (e.g., a single LiDAR scan line) by local curvature, estimated from the angle between a point and its immediate former and posterior neighbors.
Useful for edge extraction (LOAM-style).

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`): The input point cloud layer name.
  **Must be sorted for meaningful results**, and have a ``ring`` point field (``uint16``, as in LiDAR clouds, or ``float``).

* **output\_layer\_larger\_curvature** (:cpp:type:`std::string`, optional): Output layer for points with larger curvature (often "edges").

* **output\_layer\_smaller\_curvature** (:cpp:type:`std::string`, optional): Output layer for points with smaller curvature (often "flatter" surfaces).

* **output\_layer\_other** (:cpp:type:`std::string`, optional): Output layer for points that do not fall into the above two categories.

* **max\_cosine** (``float``, required): A threshold related to the angle of the local neighborhood for classifying high curvature.

* **min\_clearance** (``float``, required): The minimum distance a neighbor must be to be considered in the curvature calculation (m).

* **max\_gap** (``float``, required): The maximum gap distance between a point and its neighbor (m).

The three numeric parameters above accept dynamic formulas, e.g. `"0.02*ESTIMATED_OBSERVATION_RADIUS"`.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterCurvature
        params:
          input_pointcloud_layer: 'raw_sorted'
          output_layer_larger_curvature: 'edges'
          output_layer_smaller_curvature: 'planes'
          max_cosine: 0.5
          min_clearance: 0.02
          max_gap: 1.0

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_curvature_example.png
   :alt: Screenshot showing point cloud before and after applying FilterCurvature

|

---

Filter: `FilterDecimate`
------------------------

**Description**: Naive point cloud downsampling that reduces the number of points by keeping only one out of every N points.
The filter can be configured either with a fixed decimation factor or by specifying a target maximum size (in which case the decimation factor is computed automatically).

If the output layer already exists, new points are accumulated on it; previous contents are not cleared.

.. note::
   This filter is non-deterministic regarding the spatial distribution of points, as it relies purely on the internal storage order.
   For spatially-aware downsampling, consider using :cpp:class:`FilterDecimateVoxels` or :cpp:class:`FilterDecimateAdaptive` instead.

**Parameters**:

* **input\_layer** (:cpp:type:`std::string`, default: `raw`): The input point cloud layer name.

* **output\_layer** (:cpp:type:`std::string`): The output layer name for the decimated cloud.

* **decimation** (:cpp:type:`uint32\_t`, default: `0`): Keep one out of every N points.
  If greater than 0, this parameter takes precedence over ``target_max_size``.
  For example, ``decimation=10`` keeps every 10th point, resulting in approximately 10% of the original points.

* **target\_max\_size** (:cpp:type:`uint64\_t`, default: `0`): Target maximum number of points in the output cloud.
  Used only if ``decimation`` is 0.
  The decimation factor is computed automatically to achieve approximately this many output points.

.. code-block:: yaml

    filters:
      #...
      # Example 1: Fixed decimation factor
      - class_name: mp2p_icp_filters::FilterDecimate
        params:
          input_layer: 'raw'
          output_layer: 'decimated'
          decimation: 5  # Keep every 5th point

      # Example 2: Target maximum size
      - class_name: mp2p_icp_filters::FilterDecimate
        params:
          input_layer: 'raw'
          output_layer: 'decimated'
          target_max_size: 10000  # Aim for ~10k points

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_decimate_example.png
   :alt: Screenshot showing point cloud before and after applying FilterDecimate

|

---


.. _FilterDecimateAdaptive:

Filter: `FilterDecimateAdaptive`
--------------------------------

**Description**: Accepts an input point cloud, voxelizes it, and generates a new layer with an adaptive sampling to aim for a specific desired output point count.

More than one output layer can be requested, each one with its own target point count (see `outputs` below). All of them are then sampled from one single voxelization pass, which is the dominant cost, instead of chaining several instances of this filter.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`, default: `raw`): The input point cloud layer name.

* **output\_pointcloud\_layer** (:cpp:type:`std::string`): The output layer name for the adaptively decimated cloud.

* **desired\_output\_point\_count** (``unsigned int``, default: `1000`): The target number of points in the output cloud.

* **outputs** (sequence, optional): A list of output layers, each entry holding its own `output_pointcloud_layer` and `desired_output_point_count`. Mutually exclusive with the two single-output parameters above.

* **minimum\_input\_points\_per\_voxel** (``unsigned int``, default: `1`): Voxels with fewer points than this threshold will not generate any output point.

* **voxel\_size** (``float``, default: `0.10`): The size of the voxel grid used for downsampling (m).

* **decimate\_method** (:cpp:enum:`mp2p_icp_filters::DecimateMethod`, default: `DecimateMethod::FirstPoint`): Which point represents each voxel, as in `FilterDecimateVoxels`_. Since this filter walks the voxels in as many rounds as needed to reach the desired point count, note that `DecimateMethod::FirstPoint` (the fastest) and `DecimateMethod::RandomPoint` take successive points out of each voxel, in insertion order or starting at a random offset, respectively; whereas `DecimateMethod::ClosestToAverage` and `DecimateMethod::VoxelAverage` summarize the whole voxel and hence yield **one point per voxel only**, so the output cannot be larger than the number of valid voxels. `DecimateMethod::VoxelAverage` outputs the average position, with the per-point fields (intensity, ring, timestamp, ...) of the input point closest to it.

* **parallelization\_grain\_size** (:cpp:type:`size\_t`, default: `16384`): Grain size for parallel processing of input clouds (used when TBB is enabled).

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterDecimateAdaptive
        params:
          input_pointcloud_layer: 'raw'
          output_pointcloud_layer: 'adaptively_decimated'
          desired_output_point_count: 5000
          voxel_size: 0.2

And the multiple-outputs form, e.g. to obtain a denser cloud to feed a local map and a sparser one to feed ICP:

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterDecimateAdaptive
        params:
          input_pointcloud_layer: 'raw'
          voxel_size: 0.15
          outputs:
            - output_pointcloud_layer: 'decimated_for_map'
              desired_output_point_count: 10000
            - output_pointcloud_layer: 'decimated_for_icp'
              desired_output_point_count: 3000

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_decimate_adaptive_example.png
   :alt: Screenshot showing point cloud before and after applying FilterDecimateAdaptive

|

---

Filter: `FilterDecimateRangeAdaptive`
--------------------------------------

**Description**: Range-adaptive voxel decimation following EllipseLIO (arXiv:2605.21150, Eqs. 1-3).
The input cloud is split into radial bins of width ``bin_width`` meters. Within bin ``i`` (points
at distance ``[i, i+1) * bin_width`` from the sensor), the voxel size is set to the estimated
scan-line separation at that range:

.. math::

   v_i = \mathrm{clamp}\!\left(\frac{(i+1)\cdot\theta}{\beta-1},\; v_{\min},\; v_{\max}\right)

where :math:`\theta` is the vertical field-of-view (rad) and :math:`\beta` is the number of scan
lines.  Each bin is independently voxelised (first point per voxel), and the outputs are unioned.

Effect: near surfaces are kept at high density while distant points are aggressively decimated,
retaining geometric fidelity across scale and preventing divergence of ICP on large-scale scenes.

**Auto-derivation**: When ``vertical_fov_rad`` or ``num_scan_lines`` are set to 0, they are
automatically estimated from the ``ring`` channel of the input cloud (if present).  This lets a
single YAML config work across heterogeneous LiDAR sensors without retuning.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`, default: `raw`): Input point cloud layer.

* **output\_pointcloud\_layer** (:cpp:type:`std::string`): Output layer for the decimated cloud.

* **vertical\_fov\_rad** (``double``, default: `0`): LiDAR vertical field-of-view in
  radians. If 0, auto-derived from the elevation spread of points carrying a ``ring`` channel.

* **num\_scan\_lines** (``unsigned int``, default: `0`): Number of scan lines (rings).
  If 0, auto-derived as ``max(ring_id) + 1`` from the cloud's ring channel.

* **bin\_width** (``double``, default: `1.0`): Radial bin width in meters.

* **max\_range** (``double``, default: `0`): Maximum range (m). 0 means use the farthest
  point in the cloud.

* **min\_voxel\_size** (``double``, default: `0.05`): Minimum voxel size clamp (m).

* **max\_voxel\_size** (``double``, default: `2.0`): Maximum voxel size clamp (m).

* **min\_input\_points\_per\_voxel** (``unsigned int``, default: `1`): Minimum number of
  points a voxel must contain to produce an output point.

* **parallelization\_grain\_size** (:cpp:type:`size\_t`, default: `16384`): TBB grain size.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterDecimateRangeAdaptive
        params:
          input_pointcloud_layer: 'raw'
          output_pointcloud_layer: 'decimated'
          vertical_fov_rad: 0        # auto from rings
          num_scan_lines: 0          # auto from ring channel
          bin_width: 1.0
          min_voxel_size: 0.05
          max_voxel_size: 2.0

|

---

.. _FilterDecimateVoxels:

Filter: `FilterDecimateVoxels`
------------------------------

**Description**: Builds a new layer with a decimated version of one or more input layers using a uniform voxel grid.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::vector<std::string>`, default: `[raw]`): One or more input layers to read and merge points from.

* **error\_on\_missing\_input\_layer** (``bool``, default: `true`): If `true`, an exception is thrown if an input layer is missing.
  Otherwise, it's silently ignored.

* **output\_pointcloud\_layer** (:cpp:type:`std::string`): The output point cloud layer name.
  New points are appended if the layer already exists.

* **voxel\_filter\_resolution** (``float``, default: `1.0f`): Size of each voxel edge (m).

* **use\_tsl\_robin\_map** (``bool``, default: `true`): Whether to use `tsl::robin_map` (faster at any cloud size) or `std::map` (slower, but with somewhat lower peak memory usage) as the container implementation.
  It has no effect with `DecimateMethod::ClosestToAverage` and `DecimateMethod::VoxelAverage`, which use neither of them.

* **minimum\_input\_points\_to\_filter** (:cpp:type:`uint32\_t`, default: `0`): If the total number of input points is less than this, all points are passed through without decimation.

* **flatten\_to** (``std::optional<double>``): If defined, the 3D points are "flattened" into a 2D planar cloud at a constant height :math:`z`.
  Additional point fields (ring, intensity, timestamp) are copied from the input point each output point stands for.

* **decimate\_method** (:cpp:enum:`DecimateMethod`, required): The method to pick the representative point for each voxel:

  * **DecimateMethod::FirstPoint**: Picks the first point inserted into the voxel (the fastest method).
  * **DecimateMethod::ClosestToAverage**: Picks the point closest to the average position of all voxel points.
  * **DecimateMethod::VoxelAverage**: Calculates and uses the average position of all voxel points (a new point), with the other per-point fields of the point closest to it.
  * **DecimateMethod::RandomPoint**: Picks one of the voxel points at random.

  With `DecimateMethod::ClosestToAverage` and `DecimateMethod::VoxelAverage`, output points are sorted by the first input point of their voxels.
  If ``flatten_to`` is used, each :math:`(x,y)` cell keeps the point of the first of its voxels in that same order.
  With the other methods, the order is that of the container.

* **minimum_points_per_voxel** (:cpp:enum:`uint32_t`, default: `0`): Minimum number of points in each voxel to use that voxel output.
  It applies to all `decimate_method` options, except `DecimateMethod::FirstPoint`.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterDecimateVoxels
        params:
          input_pointcloud_layer: [ 'raw', 'intensity_low' ]
          output_pointcloud_layer: 'decimated'
          voxel_filter_resolution: 0.1
          decimate_method: 'DecimateMethod::VoxelAverage'

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_decimate_voxels_example.png
   :alt: Screenshot showing point cloud before and after applying FilterDecimateVoxels

|

---

Filter: `FilterDeleteLayer`
---------------------------

**Description**: Completely removes one or more point layers from the metric map.

**Parameters**:

* **pointcloud\_layer\_to\_remove** (:cpp:type:`std::vector<std::string>`): One or more layers to remove.

* **error\_on\_missing\_input\_layer** (``bool``, default: `true`): If `true`, an exception is thrown if a layer to be removed does not exist.
  Otherwise, it's silently ignored.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterDeleteLayer
        params:
          pointcloud_layer_to_remove: [ 'raw', 'temp_layer' ]
          error_on_missing_input_layer: false

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_delete_layer_example.png
   :alt: Screenshot showing point cloud before and after applying FilterDeleteLayer

|

---

Filter: `FilterDeskew`
----------------------

**Description**: Deskew (motion compensate) a point cloud from a moving LiDAR.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`, default: `raw`):
  The input point cloud layer name.

* **output\_pointcloud\_layer** (:cpp:type:`std::string`, optional):
  The output layer name. Required unless `in_place` is `true`.

* **in\_place** (``bool``, default: `false`):
  If `true`, the deskewed points replace the input layer (most efficient).

* **output\_layer\_class** (:cpp:type:`std::string`, default: `mrpt::maps::CGenericPointsMap`):
  The class name for the output layer if it needs to be created.

* **silently\_ignore\_no\_timestamps** (``bool``, default: `false`):
  If `true`, no exception is thrown if the input layer lacks timestamps.

* **method** (:cpp:enum:`MotionCompensationMethod`, default: `Linear`):
  The motion compensation method used to interpolate or integrate point positions:
  
  * **MotionCompensationMethod::None** - No compensation; all points are assumed to be acquired at the same vehicle pose.
  * **MotionCompensationMethod::Linear** - Constant velocity (linear and angular) model using the provided `twist`.
  * **MotionCompensationMethod::IMU** - Integration using IMU data with constant linear acceleration and angular velocity.
  * **MotionCompensationMethod::IMUh** - Higher-order IMU integration assuming constant jerk and angular acceleration.
  * **MotionCompensationMethod::IMUt** - Trapezoidal IMU integration using constant linear acceleration and angular velocity.

* **twist** (:cpp:type:`std::optional<mrpt::math::TTwist3D>`):
  The velocity (linear and angular) of the vehicle in the local frame.
  Required by `method=Linear`. With the IMU methods, if defined, its linear part is the velocity at the
  scan reference time (t=0), unless `use_twist_with_imu_methods=false`.
  May be dynamically bound via the `mp2p_icp::Parameterizable` API.

* **use\_twist\_with\_imu\_methods** (``bool``, default: `true`):
  If `false`, the IMU methods use `twist` only as a fallback, and take the velocity sample of the
  `LocalVelocityBuffer` at its own stamp, integrating the IMU from there (e.g. a state estimator's velocity at the
  previous scan, carried to this one with the IMU). If no velocity sample falls within the sample
  window (twice the scan time span around t=0, see `time_span_layer`), a defined `twist` is used at t=0 as with `true`.
  Requires `mola_imu_preintegration` newer than 3.0.1 to rotate that sample into the frame of t=0.

* **ignore\_accelerometer** (``bool``, default: `false`):
  If `true`, the IMU methods integrate only the gyroscope: the velocity at t=0 (or that of the
  buffer's sample) is held constant over the scan.

* **time\_span\_layer** (:cpp:type:`std::string`, default: empty, the input layer):
  With the IMU methods, the layer whose per-point times give the time span of the sweep, which sets the sample
  window. Set it to the unfiltered cloud (e.g. `raw`) if the input layer was filtered before, for instance by range:
  the points left may cover only a small part of the sweep, and a window sized after them may miss the samples that the
  integration starts from. Such a cloud would be passed through without de-skew (with a throttled warning, and counted in
  `clouds_without_deskew()`), or de-skewed with the `twist` at t=0 instead of the buffer's velocity.

* **points\_already\_global** (``bool``, default: `false`):
  If `true`, the input points are already expressed in global coordinates (e.g. in sm2mm pipelines).
  When enabled, `robot_pose` must be provided to reference the global transformation.

* **robot\_pose** (:cpp:type:`mrpt::math::TPose3D`, optional):
  The robot's pose in global coordinates.
  Only used when `points_already_global=true`.

* **bias\_acc** (:cpp:type:`mrpt::math::TVector3D`, default: `[0, 0, 0]`):
  Accelerometer bias in **sensor frame** coordinates.
  Used for IMU-based motion compensation methods.

* **bias\_gyro** (:cpp:type:`mrpt::math::TVector3D`, default: `[0, 0, 0]`):
  Gyroscope bias in **sensor frame** coordinates.

* **gravity\_vector** (:cpp:type:`mrpt::math::TVector3D`, default: `[0, 0, -9.81]`):
  Gravity vector in **global frame** coordinates.
  Used when integrating IMU data to maintain alignment with world gravity.

---

**YAML Example**

.. code-block:: yaml

    filters:
      # ...
      - class_name: mp2p_icp_filters::FilterDeskew
        params:
          input_pointcloud_layer: 'raw'
          output_pointcloud_layer: 'deskewed'
          method: 'MotionCompensationMethod::Linear'   # Normally, use `IMU` if you have an IMU, or `Linear` otherwise
          twist: [vx, vy, vz, wx, wy, wz]
          #bias_acc: [0.00, 0.0, 0.0]
          #bias_gyro: [0.0, 0.0, 0.0]
          #gravity_vector: [0, 0, -9.81]
          # IMPORTANT: In the context of sm2mm, set this to 'true' since 
          # de-skew happens with points already in global coordinates
          # so we need the robot pose to correct points:
          #points_already_global: true
          robot_pose: [robot_x, robot_y, robot_z, robot_yaw, robot_pitch, robot_roll]

---

**Notes**:

* The input layer must contain timestamps, so it can be either of class `mrpt::maps::CPointsMapXYZIRT`,
  or `mrpt::maps::CGenericPointsMap` with a timestamp field named `t`.
* Timestamps are assumed to be in seconds relative to a reference time (e.g., scan start).
  Use `FilterAdjustTimestamps` to adjust this if necessary.
* If timestamps are missing and `silently_ignore_no_timestamps=false`, an exception is thrown.

---

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_deskew_example.png
   :alt: Screenshot showing point cloud before and after applying FilterDeskew

|

---

Filter: `FilterFartherPointSampling`
------------------------------------

**Description**: Subsamples a cloud using the **Farther Point Sampling (FPS)** algorithm, aiming for a desired number of output points.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`, default: `raw`): The input point cloud layer name.

* **output\_pointcloud\_layer** (:cpp:type:`std::string`): The output layer name for the sampled cloud.

* **desired\_output\_point\_count** (``unsigned int``, default: `1000`): The target number of points in the output cloud.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterFartherPointSampling
        params:
          input_pointcloud_layer: 'raw'
          output_pointcloud_layer: 'sampled'
          desired_output_point_count: 2000

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_farther_point_sampling_example.png
   :alt: Screenshot showing point cloud before and after applying FilterFartherPointSampling

|

---

.. _FilterInsertPoint:

Filter: `FilterInsertPoint`
---------------------------

**Description**: Appends one point to a point cloud layer (a `mrpt::maps::CSimplePointsMap`, created if it does not exist). Its coordinates may be formulas of the pipeline variables, e.g. to collect the keyframe positions while building a map with ``sm2mm``, as seeds for `FilterTraversability`_. Note that ``sm2mm`` runs its ``filters`` once per handled observation: this is one point per keyframe only if one sensor is processed (e.g. only point clouds are handled by the generators).

**Parameters**:

* **target\_layer** (:cpp:type:`std::string`): The layer to append the point to.

* **point** (sequence of 3 formulas): The point coordinates ``[x, y, z]``.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterInsertPoint
        params:
          target_layer: 'trajectory'
          point: [robot_x, robot_y, robot_z]

|

---

.. _FilterMerge:

Filter: `FilterMerge`
---------------------

**Description**: Takes a point cloud layer (or a :cpp:class:`mrpt::maps::CVoxelMap` layer) and inserts it into another existing layer of arbitrary metric map type.
This uses the target layer's standard `insertObservation()` method.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`): The point cloud or map layer to be inserted.

* **target\_layer** (:cpp:type:`std::string`): The destination layer into which the points will be merged.

* **input\_layer\_in\_local\_coordinates** (``bool``, default: `false`): If `true`, the `input\_pointcloud\_layer` is assumed to be in the vehicle frame and is transformed by `robot\_pose` before insertion.

* **robot\_pose** (:cpp:type:`mrpt::math::TPose3D`): The pose of the robot/vehicle. Required if `input\_layer\_in\_local\_coordinates` is `true`.

* **min\_distance\_to\_target** (:cpp:type:`double`, default: `0`): If larger than zero, only the points without any point of the target layer closer than this distance [m] are inserted, e.g. to add the surfaces that a map does not hold yet without a second copy of the rest. It may be a formula. The target layer must support nearest neighbor queries. The points of the input are not compared with each other, and those that are not finite are dropped.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterMerge
        params:
          input_pointcloud_layer: 'local_scan'
          target_layer: 'global_map'
          input_layer_in_local_coordinates: true

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_merge_example.png
   :alt: Screenshot showing point cloud before and after applying FilterMerge

|

---

Filter: `FilterMLS`
-------------------

**Description**: Applies a **Moving Least Squares (MLS)** surface reconstruction filter to a point cloud for smoothing, normal estimation, and optional upsampling, mimicking the functionality of PCL's :cpp:class:`pcl::MovingLeastSquares`. The filter computes a weighted polynomial surface in the local neighborhood of each point.

The computed normals are stored as new per-point fields in the output map: ``normal_x``, ``normal_y``, and ``normal_z``.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`): The point cloud layer used to **build** the MLS surface (i.e., the source of the local neighborhoods).

* **output\_pointcloud\_layer** (:cpp:type:`std::string`): The layer where the smoothed/projected points and their computed normals will be stored.

* **distinct\_cloud\_layer** (:cpp:type:`std::string`, optional): Required if :cpp:member:`upsampling_method` is set to ``DISTINCT_CLOUD``. Points from this layer are projected onto the surface computed from :cpp:member:`input_pointcloud\_layer`.

* **search\_radius** (``double``, required): The search radius (in meters) for finding neighbors to fit the MLS surface.

* **polynomial\_order** (``int``, required): The order of the polynomial to fit (e.g., ``1`` for planar, ``2`` for quadratic).

* **min\_neighbors\_for\_fit** (``int``, default: `3`): The minimum number of neighbors required within the search radius to successfully compute the MLS fit.

* **projection\_method** (:cpp:enum:`ProjectionMethod`, default: ``FilterMLS::ProjectionMethod::SIMPLE``): The method used for projecting points onto the fitted surface:

  * **SIMPLE**: Projects the point along the normal direction onto the polynomial surface.

* **upsampling\_method** (:cpp:enum:`UpsamplingMethod`, default: ``FilterMLS::UpsamplingMethod::NONE``): The method to determine which points are processed:

  * **NONE**: The points from :cpp:member:`input_pointcloud\_layer` are smoothed/projected.
  * **DISTINCT\_CLOUD**: The points from :cpp:member:`distinct\_cloud\_layer` are projected onto the surface built from :cpp:member:`input\_pointcloud\_layer`.

* **parallelization\_grain\_size** (:cpp:type:`size\_t`, default: `1024`): Grain size for parallel processing of query points when TBB is enabled.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterMLS
        params:
          # The layer containing the point cloud used to compute the MLS surface.
          # This is the 'source' cloud for the surface fitting.
          input_pointcloud_layer: "raw"

          # The layer where the smoothed/projected points and their normals will be
          # stored. If it doesn't exist, it will be created.
          output_pointcloud_layer: "mls"

          # The class name for output layer if it does not exist and needs to be
          # created. Empty means same class than input.
          output_layer_class: "mrpt::maps::CGenericPointsMap"

          # ====================================================================
          # MLS Core Parameters
          # ====================================================================

          # Search radius (in meters) for finding neighbors around each query point.
          # A larger radius results in a smoother but potentially less detailed surface.
          search_radius: 0.10

          # Order of the polynomial to fit to the local neighborhood.
          # 1: Planar fit (fastest, basically a weighted PCA for normals).
          # 2: Quadratic fit (standard for curvature/better smoothing).
          polynomial_order: 2

          # Minimum number of neighbors required to successfully compute a fit.
          min_neighbors_for_fit: 10

          # ====================================================================
          # Smoothing / Projection Method
          # ====================================================================

          # Method for projecting points onto the fitted polynomial surface.
          # SIMPLE: Project point along the normal direction to the polynomial at
          #         the projected (u,v) location. (Fast and robust).
          projection_method: FilterMLS::ProjectionMethod::SIMPLE

          # Method for determining which points to smooth/project.
          # NONE: Smooth the 'input_pointcloud_layer' itself (standard smoothing).
          # DISTINCT_CLOUD: Build the surface from 'input_pointcloud_layer', but
          #                 project the points from 'distinct_cloud_layer' onto it
          #                 (used for upsampling or projection).
          upsampling_method: FilterMLS::UpsamplingMethod::NONE

          # Required only if upsampling_method is DISTINCT_CLOUD.
          # distinct_cloud_layer: "sparse_scan"

          # ====================================================================
          # Parallelization
          # ====================================================================

          # If TBB is enabled, this is the grain size for parallel execution.
          parallelization_grain_size: 1024

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_mls_example.png
   :alt: Screenshot showing point cloud before and after applying FilterMLS

|

---

Filter: `FilterNormalizeIntensity`
----------------------------------

**Description**: Normalizes the intensity channel of a point cloud layer such that intensity values end up in the range :math:`[0, 1]`.
The data is updated **in-place** in the input/output layer.

**Parameters**:

* **pointcloud\_layer** (:cpp:type:`std::string`): The point cloud layer to process.

* **remember\_intensity\_range** (``bool``, default: `false`): If `true`, the filter keeps an internal record of the minimum and maximum intensities observed in past clouds to maintain a consistent normalization.

* **fixed\_maximum\_intensity** (``double``, default: `0.0`): If non-zero, this value is used as the fixed maximum intensity for normalization.

* **fixed\_minimum\_intensity** (``double``, default: `0.0`): If `fixed\_maximum\_intensity` is non-zero, this value is used as the fixed minimum intensity for normalization.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterNormalizeIntensity
        params:
          pointcloud_layer: 'raw'
          remember_intensity_range: true

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_normalize_intensity_example.png
   :alt: Screenshot showing point cloud before and after applying FilterNormalizeIntensity

|

---

Filter: `FilterNormals`
-----------------------

**Description**: Estimates per-point surface normals, in place, as the eigenvector of the smallest
eigenvalue of the covariance of the k nearest neighbors of each point.
It adds the ``normal_x``, ``normal_y``, ``normal_z`` fields to the input layer, which must support
extra per-point fields (e.g. ``mrpt::maps::CGenericPointsMap``).
If the layer has the ``view_x/y/z`` fields (see the ``Generator``), normals are flipped to point
towards the sensor, i.e. outside of solid bodies. Points with fewer than 3 neighbors get a zero normal.
Unlike ``FilterMLS``, points are not moved nor resampled, so this is much cheaper.

**Parameters**:

* **pointcloud_layer** (:cpp:type:`std::string`): The layer to which normals are added.

* **knn** (``unsigned int``, default: `10`): Number of nearest neighbors (including the point itself) used in the fit. Must be at least 3.

* **max_search_distance** (``float``, default: `1.0`): Neighbors farther than this distance [m] are ignored.

* **parallelization_grain_size** (:cpp:type:`size_t`, default: `1024`): When TBB is enabled, the minimum number of points processed per parallel task.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterNormals
        params:
          pointcloud_layer: 'raw'
          knn: 10
          max_search_distance: 1.0

**Usage tips**:

* The cost is dominated by building the KD-tree and the neighbor searches: on a dense 3D LiDAR scan
  it can take tens of milliseconds, so prefer running it on a decimated cloud when possible.
* For sparse (decimated) clouds, increase ``max_search_distance`` so that enough neighbors are found.

|

---

Filter: `FilterPointCovariances`
--------------------------------

**Description**: Estimates, in place, the covariance of each point's neighborhood in metric units
(m^2): the sample covariance about the centroid of the k nearest neighbors in the same layer
(including the point itself) within ``max_search_distance``, with its eigenvalues kept as found
but floored at ``eigenvalue_floor``. Points with fewer than ``min_neighbors`` neighbors get a zero
covariance. It adds the ``cov_xx``, ``cov_xy``, ``cov_xz``, ``cov_yy``, ``cov_yz``, ``cov_zz``
fields to the layer, which must support extra per-point fields (e.g.
``mrpt::maps::CGenericPointsMap``). These are what ``Matcher_VoxelCell`` reads with
``scan_side: point_covs``.

**Parameters**:

* **pointcloud_layer** (:cpp:type:`std::string`): The layer to which the covariances are added.

* **knn** (``unsigned int``, default: `20`): Number of nearest neighbors (including the point itself).

* **max_search_distance** (``float``, default: `2.0`): Neighbors farther than this [m] are ignored.

* **min_neighbors** (``unsigned int``, default: `5`): Fewer neighbors give a zero covariance.

* **eigenvalue_floor** (``double``, default: `1e-4`): Lower bound of every eigenvalue [m^2].

**Example**:

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterPointCovariances
        params:
          pointcloud_layer: 'decimated_for_icp'
          knn: 20
          max_search_distance: 2.0

|

---

Filter: `FilterPlanePatches`
----------------------------

**Description**: Extracts large planar patches from a point layer and appends them to
:cpp:member:`mp2p_icp::metric_map_t::planes`, each with the surface area it was fitted from.

Unlike `FilterEdgesPlanes`, which labels individual *points* as planar in the LOAM sense, this
produces actual patches: a plane equation, a centroid, and an extent. That is what an estimator
needs when it has to weigh one surface against another, e.g. to read gravity off the assumption
that large patches in a built environment are plumb or level.

The extraction is greedy and seeded by per-point normals: voxel-downsample, estimate a normal for
every remaining point once from its k nearest neighbors, then repeatedly take the seed whose plane
holds the most points, refit that plane by PCA on its inliers, and remove them. A patch is kept
only if its smaller in-plane extent reaches ``min_span``, which is what separates a wall from a
sliver fitted across a cluttered surface. The reported area counts occupied cells of a grid laid
out *in the plane*, not inlier points, so a surface that happens to straddle a voxel boundary is
not credited with twice its real area.

Deterministic by construction: the seeds are a fixed stride through the surviving points rather
than a random sample, so two runs over the same scan produce identical patches regardless of
thread count.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`, default: `raw`): The input point cloud layer name.

* **clear\_previous** (``bool``, default: `true`): Empty `planes` before appending. Leave on for a per-scan observation map.

* **voxel\_size** (``double``, default: `0.10`): Downsampling applied before anything else (m). Also sets the resolution of the area count.

* **distance\_threshold** (``double``, default: `0.06`): Maximum point-to-plane distance for an inlier (m).

* **normal\_agreement\_deg** (``double``, default: `12.0`): Maximum angle between a point's own normal and the candidate plane's (deg).

* **min\_points** (:cpp:type:`uint32\_t`, default: `300`): Minimum inlier count for a patch. At the default voxel size, 300 points is 3 m2.

* **min\_span** (``double``, default: `1.5`): Minimum extent along the *shorter* in-plane axis (m).

* **range\_min** / **range\_max** (``double``, defaults: `1.0` / `60.0`): Points outside this range from the layer origin are ignored (m).

* **max\_patches** (:cpp:type:`uint32\_t`, default: `12`): Stop after this many patches.

* **normal\_knn** (:cpp:type:`uint32\_t`, default: `13`): Neighbors used to estimate each point's normal.

* **seed\_candidates** (:cpp:type:`uint32\_t`, default: `120`): How many seeds to try per patch. Cost is linear in this.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterPlanePatches
        params:
          input_pointcloud_layer: 'deskewed'
          voxel_size: 0.10
          min_points: 300
          min_span: 1.5
          max_patches: 12

.. note::

   The extraction is not cheap: on a 128-beam scan of a construction site it costs about 75 ms
   per scan, which is more than a whole real-time LIO pipeline's budget. Enable it only where the
   patches are actually consumed.

|

---

Filter: `FilterPlaneSegmentation`
---------------------------------

**Description**: Segments the large planar surfaces (ground, walls, facades, ceilings...) of a point
layer, meant for whole maps of 1e6 to 1e7 points as well as single scans. It is a thin wrapper of the
library function :cpp:func:`mp2p_icp_filters::segment_planes` (``mp2p_icp_filters/plane_segmentation.h``),
which also returns, for every plane, its unit normal and offset (``n.p = d``), centroid, sorted inlier
indices, covered area, thickness (RMS and 95th percentile of the point-to-plane distances), oriented
extent in the plane, and the covariance of the plane parameters. Unlike `FilterPlanePatches` (a greedy
extractor of a few patches per scan), it labels every point and keeps close parallel surfaces apart.

The algorithm:

1. The cloud is reduced to one representative per voxel, with a normal from the voxel's own points
   (robust to a few points of a surface next to it), or from its nearest neighbor representatives,
   at a wider scale if the map is noisy.
2. Region growing from the flattest representatives: a neighbor joins a region if it lies close to the
   region's plane (refitted as it grows, with a tolerance that follows the measured noise) and its normal
   agrees. Curved surfaces are split into near-planar pieces.
3. Conservative merging: two segments merge only if their normals agree, the smaller one lies on the plane
   of the larger one, they are adjacent, and their union is still flat. Two parallel walls 10 cm apart
   stay separate.
4. Multi-plane refinement on the original points: each point goes to the closest plane among those of its
   voxel and of the neighbor voxels, then each plane is refitted by robust total least squares (Cauchy
   kernel). Planes are rejected by number of points, area, thickness, and normal support: fewer than half
   of their points in voxels whose normal (from the voxel's own points or from its neighbor representatives)
   agrees with the plane. This rejects slabs cut through vegetation.

No orientation is assumed (no "walls are vertical" priors). The result is deterministic and does not
depend on the number of threads.

**Outputs** (all optional):

* **output\_layer\_planes** (:cpp:type:`std::string`): Layer for the points of all planes, with all the input point fields.
* **output\_layer\_others** (:cpp:type:`std::string`): Layer for the points not on any plane.
* **plane\_id\_field** (:cpp:type:`std::string`): Name of a ``uint16`` per-point field with the plane of each point:
  0 for none, ``k`` for the k-th plane found by this call (by decreasing number of points). It is written to
  ``output_layer_planes`` if set, otherwise to the input layer itself, which must then support extra fields
  (e.g. ``mrpt::maps::CGenericPointsMap``). Ids restart at each call: they match ``metric_map_t::planes``
  only with ``clear_previous_planes: true``, and points appended to an existing planes layer by different
  calls may share ids. Use a fresh output layer per call if that matters.
* **store\_planes** (``bool``, default: `true`): Append the planes (with area and number of points) to ``metric_map_t::planes``.
* **clear\_previous\_planes** (``bool``, default: `true`): Empty ``metric_map_t::planes`` first.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`): The input point cloud layer name.
* **voxel\_size** (``double``, default: `0.10`): Sampling resolution (m). Parallel surfaces closer than about this cannot be told apart. Also the cell size of the area estimate.
* **normal\_knn** (:cpp:type:`uint32\_t`, default: `16`): Neighbors used for normals, and for the region growing graph.
* **normal\_radius** (``double``, default: `0.50`): Neighbors farther than this are ignored (m). Larger values bridge the rings of sparse scans.
* **normal\_agreement\_deg** (``double``, default: `10.0`): Region growing: maximum angle between a representative's normal and the region's (deg).
* **distance\_threshold** (``double``, default: `0.03`): Region growing: minimum tolerance for the distance to the region's plane (m). Keep it below half the gap between parallel surfaces that must stay apart.
* **inlier\_distance** (``double``, default: `0.08`): Maximum point-to-plane distance of an inlier (m). Wider than any systematic error to be measured against the plane, but narrower than the gap to a parallel surface.
* **max\_thickness** (``double``, default: `0.04`): Planes with a larger RMS inlier distance are rejected (m).
* **min\_area** (``double``, default: `2.0`): Minimum covered area of a plane (m2).
* **min\_points** (:cpp:type:`uint32\_t`, default: `100`): Minimum inliers of a plane.
* **merge\_normal\_deg** (``double``, default: `3.0`): Merging: maximum angle between the two normals (deg).
* **merge\_offset** (``double``, default: `0.05`): Merging: maximum distance from the centroid of the smaller segment to the plane of the larger one (m).
* **merge\_max\_gap** (``double``, default: `0.50`): Merging: segments must be within (roughly) this distance of each other (m).
* **viewpoint** (``[x, y, z]``, default: `[0, 0, 0]`): Normals are oriented towards this point.
* **parallelization\_grain\_size** (:cpp:type:`size\_t`, default: `4096`): When TBB is enabled, the grain size of the parallel loops.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterPlaneSegmentation
        params:
          input_pointcloud_layer: 'map'
          output_layer_planes: 'planes'
          output_layer_others: 'non_planes'
          plane_id_field: 'plane_id'
          min_area: 2.0

**Usage tips**:

* Cost: about 1 s per 1e6 points, 7 s for 1e7, and about 1 GB of memory per 1e7 points (measured with 56 threads).
* For sparse clouds (a few scans of a 16-ring LiDAR), use a ``voxel_size`` close to the point spacing
  and a ``normal_radius`` that spans several rings, e.g. 0.2 and 1.5.

|

---

Filter: `FilterPoleDetector`
----------------------------

**Description**: Identifies and separates points that appear to belong to a pole or vertical structure.
This is done by comparing the mean height of the points in each cell of a 2D grid with that of its neighbor cells.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`): The input point cloud layer name.

* **output\_layer\_poles** (:cpp:type:`std::string`, optional): Output layer name for points that **are** poles.

* **output\_layer\_no\_poles** (:cpp:type:`std::string`, optional): Output layer name for points that **are not** poles.

* **grid\_size** (``float``, required): Size of the 2D grid cell used for analysis (m).

* **minimum\_relative\_height** (``float``, required): Minimum height of the mean of a cell above the mean of a neighbor cell (m).

* **maximum\_relative\_height** (``float``, required): Maximum height of the mean of a cell above the mean of a neighbor cell (m).

* **minimum\_pole\_points** (:cpp:type:`uint32\_t`, default: `5`): Minimum number of points in a cell for it to be analyzed.
  Cells with fewer points go to neither output layer.

* **minimum\_neighbors\_checks\_to\_pass** (:cpp:type:`uint32\_t`, default: `3`): Minimum number of the 8 neighbor cells
  whose mean the cell rises above, within the two heights above, for its points to be a pole.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterPoleDetector
        params:
          input_pointcloud_layer: 'raw'
          output_layer_poles: 'poles'
          output_layer_no_poles: 'no_poles'
          grid_size: 1.0
          minimum_relative_height: 1.2
          maximum_relative_height: 25.0

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_pole_detector_example.png
   :alt: Screenshot showing point cloud before and after applying FilterPoleDetector

|

---

Filter: `FilterPolygon2D`
-------------------------

**Description**: Splits a point cloud into points **inside** and **outside** an arbitrary 2D polygon (defined in the XY plane), optionally further constrained by a Z range. Unlike :cpp:class:`FilterBoundingBox`, the cropping region can be a general (possibly non-convex) polygon, which is useful to match footprints that are not axis-aligned rectangles.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`, default: `raw`): The input point cloud layer name.

* **inside\_pointcloud\_layer** (:cpp:type:`std::string`, optional): The output layer name for points **INSIDE** the polygon. If empty, these points are discarded.

* **outside\_pointcloud\_layer** (:cpp:type:`std::string`, optional): The output layer name for points **OUTSIDE** the polygon. If empty, these points are discarded.

* **polygon** (``float[][2]``): The list of polygon vertices in the XY plane, as a sequence of :math:`[x, y]` pairs. At least 3 vertices are required.

* **z\_min** (``double``, default: :math:`-\infty`): Minimum :math:`z` (inclusive) kept for points inside the polygon footprint.

* **z\_max** (``double``, default: :math:`+\infty`): Maximum :math:`z` (inclusive) kept for points inside the polygon footprint.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterPolygon2D
        params:
          input_pointcloud_layer: 'raw'
          inside_pointcloud_layer: 'inside'
          outside_pointcloud_layer: 'outside'
          polygon: [[0.0, 0.0], [10.0, 0.0], [10.0, 5.0], [0.0, 5.0]]
          z_min: 0.3
          z_max: 2.0

|

---

Filter: `FilterRangeBiasCorrection`
-----------------------------------

**Description**: Corrects, in place, a systematic surface offset of LiDAR returns that depends on range and incidence angle.
Some sensors measure surfaces slightly too near or too far, by an amount that grows with range and with the obliquity of the surface.
The offset, measured along the surface normal, is modeled as :math:`d = a + b \, r + c \, \sin^2 \theta`, with :math:`r` the range
from ``sensor_origin`` and :math:`\theta` the angle between the viewing ray and the local normal. Each point is moved by :math:`-d`
along the normal oriented away from the sensor.

Normals come from the :math:`k` nearest neighbors in the same cloud; points whose neighborhood is not a well-defined plane are left
untouched. Planar points are classified as ground, slanted or wall by the vertical component of their normal, each class with its
own :math:`(a, b, c)`. The coefficients are sensor-specific and must be calibrated (e.g. against a survey map); with all of them
zero (the default) the filter does nothing.

**Parameters**:

* **pointcloud\_layer** (:cpp:type:`std::string`): The point cloud layer to correct, in place.

* **sensor\_origin** (``float[3]``, default: `[0, 0, 0]`): Sensor position in the cloud frame. Can use robot pose variables.

* **ground**, **slanted**, **wall** (``double[3]``, default: `[0, 0, 0]`): Coefficients :math:`[a, b, c]` in meters, meters per meter and meters.

* **ground\_min\_nz** (``double``, default: `0.9`), **wall\_max\_nz** (``double``, default: `0.3`): :math:`|n_z|` thresholds for the ground and wall classes.

* **k\_neighbors** (``unsigned int``, default: `16`), **min\_neighbors** (``unsigned int``, default: `6`), **max\_neighbor\_distance** (``double``, default: `1.0`): Neighborhood used for each normal.

* **max\_planarity\_ratio** (``double``, default: `0.1`), **min\_line\_ratio** (``double``, default: `0.05`): A neighborhood is a plane if its smallest eigenvalue is below ``max_planarity_ratio`` times the middle one, and the middle one is above ``min_line_ratio`` times the largest.

* **max\_correction** (``double``, default: `0.05`): Corrections are clamped to this magnitude [m].

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterRangeBiasCorrection
        params:
          pointcloud_layer: 'deskewed'
          sensor_origin: [0, 0, 0.124]
          ground: [0.0116, -0.00123, -0.0085]
          slanted: [0.0007, -0.00058, -0.0110]
          wall: [0.0044, -0.00052, -0.0172]

|

---

Filter: `FilterRemoveByVoxelOccupancy`
--------------------------------------

**Description**: Removes points from an input point cloud based on the occupancy status of the corresponding voxels in a separate :cpp:class:`mrpt::maps::CVoxelMap` layer.
This is typically used to separate **static** (high occupancy) and **dynamic** (low occupancy) objects.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`): The input point cloud to be filtered.

* **input\_voxel\_layer** (:cpp:type:`std::string`): The layer containing the occupancy data (:cpp:class:`mrpt::maps::CVoxelMap`).

* **output\_layer\_static\_objects** (:cpp:type:`std::string`, optional): Output layer for points within high-occupancy voxels ("static objects").

* **output\_layer\_dynamic\_objects** (:cpp:type:`std::string`, optional): Output layer for points within low-occupancy voxels ("dynamic objects").

* **occupancy\_threshold** (``double``, default: `0.4`): The occupancy probability threshold :math:`t` (:math:`t` and :math:`1-t` are equivalent). Points in voxels with an occupancy above :math:`\max(t,1-t)` are "static", below :math:`\min(t,1-t)` "dynamic", and those in between (uncertain), or outside of the voxel map, go to **neither** output layer. Hence, a threshold farther from 0.5 drops more points from both outputs.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterRemoveByVoxelOccupancy
        params:
          input_pointcloud_layer: 'raw'
          input_voxel_layer: 'voxel_map'
          output_layer_static_objects: 'static'
          occupancy_threshold: 0.7

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_remove_by_voxel_occupancy_example.png
   :alt: Screenshot showing point cloud before and after applying FilterRemoveByVoxelOccupancy

|

---


Filter: `FilterRemovePointCloudField`
--------------------------------------

**Description**: Unregisters (removes) one or more custom point cloud fields from a ``CGenericPointsMap`` layer.

This filter completely removes previously registered custom fields of any supported type (``float``, ``double``, ``uint16_t``, ``uint8_t``) from a point cloud layer. The fields and all their associated data are deleted, freeing the memory.

Unlike clearing data, this operation removes the field definitions themselves, as if they had never been registered. After removal, attempting to access the fields will fail unless they are registered again.

**Important**: This filter only works with layers containing ``mrpt::maps::CGenericPointsMap`` or derived classes. Other map types (like ``CSimplePointsMap``) will be silently skipped.

**Parameters**:

* **pointcloud_layer** (:cpp:type:`std::string`, default: `raw`): The point cloud layer to process.

* **field_names** (:cpp:type:`std::string` or :cpp:type:`std::vector<std::string>`, required): One or more custom field names to remove (e.g., ``intensity``, ``ring``, ``timestamp_abs``, or any user-defined field names). Can be specified as a single string or as a list/sequence.

* **throw_on_missing_field** (``bool``, default: `true`): Whether to throw an exception if any of the specified fields does not exist. If ``false``, missing fields are silently ignored.

.. code-block:: yaml

    filters:
      #...
      # Remove a single timestamp field that's no longer needed
      - class_name: mp2p_icp_filters::FilterRemovePointCloudField
        params:
          pointcloud_layer: 'raw'
          field_names: 'timestamp_abs'
          throw_on_missing_field: true

      # Remove multiple fields at once
      - class_name: mp2p_icp_filters::FilterRemovePointCloudField
        params:
          pointcloud_layer: 'raw'
          field_names: ['intensity', 'ring', 'timestamp_abs']
          throw_on_missing_field: false

|

---

Filter: `FilterRenameLayer`
---------------------------

**Description**: Renames a layer within a metric map.
This filter takes a layer (which can be of any class) and changes its key
in the map to a new name. If a layer with the output name already exists, it is overwritten.

**Parameters**:

* **input_layer** (:cpp:type:`std::string`): The current name of the layer to be renamed.

* **output_layer** (:cpp:type:`std::string`): The new name for the layer.

* **fail_if_input_layer_does_not_exist** (``bool``, default: `true`): Can be set to `false` to silently ignore missing input layers.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterRenameLayer
        params:
          input_layer: 'raw_points'
          output_layer: 'processed_points'
          fail_if_input_layer_does_not_exist: true

|

---

Filter: `FilterSetPointCloudField`
------------------------------------

**Description**: Sets a ``float`` field of every point of a point cloud layer to one value, registering the field if the
layer does not have it yet. The value may be a formula of the pipeline variables, so in ``sm2mm`` it can tag the points
of each keyframe with something about that keyframe, e.g. ``place_id``, the place stored in its metadata (-1 if none;
see :ref:`sm2mm pipelines <sm2mm_pipelines>`).

**Important**: in ``sm2mm``, apply it to the layer of the keyframe being processed (e.g. ``deskewed``), before it is
merged into the layers that accumulate the map: applied to one of those, it would set the field of all the points so far.
The layer must be able to hold custom fields (e.g. ``mrpt::maps::CGenericPointsMap``, not ``CSimplePointsMap``), and a
field of that name and another type is an error.

**Parameters**:

* **pointcloud_layer** (:cpp:type:`std::string`, default: `raw`): The point cloud layer to process.

* **field_name** (:cpp:type:`std::string`, required): The field to set (e.g. ``place``).

* **value** (``double``, required): The value of the field in all points: a number or a formula of the pipeline variables.

.. code-block:: yaml

    filters:
      #...
      # Tag the points of each keyframe with its place:
      - class_name: mp2p_icp_filters::FilterSetPointCloudField
        params:
          pointcloud_layer: 'deskewed'
          field_name: 'place'
          value: 'place_id'

|

---

Filter: `FilterSOR`
-------------------

**Description**: Statistical Outlier Removal (SOR) filter for point cloud denoising.
For each point, it computes the average distance to its k-nearest neighbors.
Points are considered outliers if their average distance is greater than
``(mean + std_dev_multiplier × std_dev)`` of the entire cloud's average distances.
This filter is effective at removing sparse noise and isolated points while preserving
the overall structure of the point cloud.

**Parameters**:

* **input_pointcloud_layer** (:cpp:type:`std::string`, default: ``"raw"``): The name of the point cloud layer to process.

* **output_layer_inliers** (:cpp:type:`std::string`, optional): The name of the output layer for points classified as inliers (non-outliers).
  If empty, inliers are not stored in a separate layer.

* **output_layer_outliers** (:cpp:type:`std::string`, optional): The name of the output layer for points classified as outliers.
  If empty, outliers are not stored in a separate layer.

* **mean_k** (``unsigned int``, default: `20`): Number of nearest neighbors to analyze for each point when computing the average distance.
  Higher values provide more robust statistics but increase computation time.

* **std_dev_mul** (``double``, default: `1.0`): Standard deviation multiplier threshold.
  Points with average distances greater than ``(mean + std_dev_mul × std_dev)`` are classified as outliers.
  Lower values make the filter more aggressive (removes more points), while higher values are more conservative.

* **parallelization_grain_size** (:cpp:type:`size_t`, default: `1024`): When TBB is enabled, the minimum number of points processed per parallel task.
  Adjust this value to optimize performance for your hardware and point cloud size.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterSOR
        params:
          input_pointcloud_layer: 'raw'
          output_layer_inliers: 'filtered'
          #output_layer_outliers: 'noise'
          mean_k: 20
          std_dev_mul: 1.0
          parallelization_grain_size: 1024

**Usage tips**:

* For dense point clouds with sparse noise (e.g., from LiDAR), start with ``mean_k=20`` and ``std_dev_mul=1.0``.
* For point clouds with more uniform noise, try increasing ``std_dev_mul`` to ``2.0`` or ``3.0`` to be more conservative.
* Adjust ``mean_k`` based on local point density: higher values for denser clouds, lower values for sparser ones.
* If you only need the cleaned point cloud, specify only ``output_layer_inliers`` and leave ``output_layer_outliers`` empty.

|

---

Filter: `FilterTransformPointCloud`
------------------------------------

**Description**: Rigidly transforms an input point cloud layer into a **new** output layer, replacing each point :math:`p_i` by :math:`p'_i = T \oplus p_i` (pose compounding operator), where :math:`T` is `pose`, or its inverse if `invert_pose` is `true`. View-direction unit vector fields (``view_x``/``view_y``/``view_z``), if present, are rotated accordingly.

Unlike `FilterMerge`_, this does not insert into an existing metric map: it always (re)creates a plain point-cloud layer of the same class as the input, so it composes with any other filter that takes a point-cloud layer as input (e.g. `FilterDecimateAdaptive`_).

Typical use case: some odometry systems voxelize incoming scans *after* transforming them into the (approximately known, e.g. from a motion-model prior) global/map frame, so voxel membership is anchored to the map rather than to the vehicle's instantaneous local frame. This filter lets a pipeline replicate that: transform local→global with ``invert_pose: false``, run a decimation filter, then transform back with ``invert_pose: true`` and the *same* `pose` so the rest of the pipeline is unaffected.

**Parameters**:

* **input_pointcloud_layer** (:cpp:type:`std::string`): The point cloud layer to be transformed.

* **output_pointcloud_layer** (:cpp:type:`std::string`): The destination layer for the transformed points. Must be different from `input_pointcloud_layer` (this filter does not transform a layer in place).

* **pose** (:cpp:type:`mrpt::math::TPose3D`): The pose :math:`T` to apply.

* **invert_pose** (``bool``, default: `false`): If `true`, apply :math:`T^{-1}` instead of :math:`T`.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterTransformPointCloud
        params:
          input_pointcloud_layer: 'deskewed'
          output_pointcloud_layer: 'deskewed_world'
          pose: [robot_x, robot_y, robot_z, robot_yaw, robot_pitch, robot_roll]
          invert_pose: false

|

---

.. _FilterTraversability:

Filter: `FilterTraversability`
------------------------------

**Description**: Finds the obstacles for a ground vehicle in a 3D point cloud, typically a whole map without dynamic objects: steep slopes, steps and drop-offs, and anything at the height of the vehicle body above the local ground. Gentle slopes remain traversable, unlike with a fixed height band relative to the vehicle.

The cloud is analyzed on a 2D grid of ``resolution``:

1. **Ground model**: the lowest point of each cell is its ground, if not too far above the lowest points around it (``ground_envelope_size``, ``ground_envelope_slope_deg``). Cells where only treetops, wall or table tops were seen get their ground interpolated from neighboring ground, up to ``ground_fill_distance``. Under tree canopies the ground hits may be meters apart, so both this distance and the envelope window must be large enough. Never observed cells take the ground of the nearest cell with ground, up to ``ground_fill_distance_unobserved``, so sparse ground stays continuous and steps are not smoothed away; as a consequence, the edge of a drop-off whose lower side was never seen is placed up to that distance past the real edge (reduce it if that matters).
2. **Per cell checks**: a cell is not traversable if the slope of a plane fitted to the ground within ``slope_window_radius`` exceeds ``max_slope_deg``, if the ground height changes by more than ``max_step`` to a neighbor cell (only next to observed cells: between never observed ones it is an artifact of the fill), or if it has at least ``body_min_points`` points between ``body_min_height`` and ``body_max_height`` above its ground (higher overhangs are ignored).
3. **Reachability** (only with ``seeds_pointcloud_layer``, e.g. the trajectory followed while mapping, see `FilterInsertPoint`_): the traversable region is grown from the seeds, traversable by definition within ``seeds_radius``, without crossing steps. Obstacles are then the border of the reachable region (including never observed cells if ``unknown_is_obstacle``, e.g. the hidden side of a drop-off) and all non traversable cells up to ``obstacle_distance`` from it. Without seeds, all non traversable observed cells are obstacles.

The outputs are points at the cell centers, at their ground height. The grid is dense over the bounding box of the input: use a coarser resolution for very large maps.

**Parameters**:

* **input\_pointcloud\_layer** (:cpp:type:`std::string`): The input 3D point cloud (map frame, z up).

* **seeds\_pointcloud\_layer** (:cpp:type:`std::string`, optional): Points known to be traversable. Enables the reachability analysis.

* **output\_layer\_obstacles** (:cpp:type:`std::string`, optional): Output layer with one point per obstacle cell.

* **output\_layer\_traversable** (:cpp:type:`std::string`, optional): Output layer with one point per reachable (or, without seeds, traversable) cell. At least one output layer must be given.

* **resolution** (``float``, default: `0.20`): Grid cell size (m).

* **max\_slope\_deg** (``float``, default: `15.0`): Maximum traversable slope (deg).

* **slope\_window\_radius** (``float``, default: `0.40`): Half size of the window to fit the ground plane (m).

* **max\_step** (``float``, default: `0.15`): Maximum ground height change between neighbor cells (m).

* **body\_min\_height**, **body\_max\_height** (``float``, default: `0.25`, `1.20`): Height band of the vehicle body above the ground (m).

* **body\_min\_points** (:cpp:type:`uint32_t`, default: `2`): Minimum points in the body band for an obstacle.

* **ground\_envelope\_size** (``float``, default: `5.0`), **ground\_envelope\_slope\_deg** (``float``, default: `15.0`): Window and tolerated slope of the ground lower envelope.

* **ground\_fill\_distance** (``float``, default: `3.0`): Maximum distance to interpolate ground into observed cells whose lowest point is not ground, e.g. under a tree canopy (m).

* **ground\_fill\_distance\_unobserved** (``float``, default: `1.0`): Maximum distance to interpolate ground into never observed cells (m).

* **seeds\_radius** (``float``, default: `0.30`): Radius around each seed point that is traversable (m).

* **unknown\_is\_obstacle** (``bool``, default: `true`): Whether never observed cells bordering the reachable region are obstacles.

* **obstacle\_distance** (``float``, default: `2.0`): Non traversable cells up to this distance from the reachable region are obstacles (m).

.. code-block:: yaml

    final_filters:
      #...
      - class_name: mp2p_icp_filters::FilterTraversability
        params:
          input_pointcloud_layer: 'static'
          seeds_pointcloud_layer: 'trajectory'
          output_layer_obstacles: 'obstacles'
          max_slope_deg: 15.0
          max_step: 0.15

|

---

Filter: `FilterVoxelSlice`
--------------------------

**Description**: Takes an input layer of type :cpp:class:`mrpt::maps::CVoxelMap` (e.g., Bonxai) and extracts a single 2D slice at a specified Z-range, collapsing the voxel column into an occupancy gridmap.

**Parameters**:

* **input\_layer** (:cpp:type:`std::string`): The input voxel map layer (:cpp:class:`mrpt::maps::CVoxelMap`).

* **output\_layer** (:cpp:type:`std::string`): The output 2D occupancy grid map layer.

* **slice\_z\_min** (``double``): The minimum Z-coordinate for the slice.

* **slice\_z\_max** (``double``): The maximum Z-coordinate for the slice.

.. code-block:: yaml

    filters:
      #...
      - class_name: mp2p_icp_filters::FilterVoxelSlice
        params:
          input_layer: 'voxel_map'
          output_layer: '2d_slice'
          slice_z_min: 0.3
          slice_z_max: 1.5

.. rubric:: Before → After Screenshot

.. image:: https://mrpt.github.io/imgs/mp2p_icp_filters_voxel_slice_example.png
   :alt: Screenshot showing point cloud before and after applying FilterVoxelSlice

|

---

Filter: ``FilterVoxelSOR``
---------------------------

**Purpose:** Remove outlier points from point clouds using a voxel-based Statistical Outlier Removal (SOR) algorithm.
This filter partitions the point cloud into voxels and performs localized outlier detection within each voxel,
making it significantly faster than global SOR methods for large-scale point clouds while maintaining accuracy.

**How it works:** The algorithm divides the input point cloud into cubic voxels of a specified size. Within each voxel,
it computes the average distance from each point to its k-nearest neighbors. Points whose average distance exceeds
a threshold (mean + std_dev_mul × standard deviation) within their local voxel are classified as outliers.
This localized approach dramatically reduces computational cost by limiting KD-tree searches to small subsets of points.

**Key parameters:**

- ``voxel_size``: Size of each voxel cube in meters (default: 2.0). Larger voxels process more points together but may miss local outliers.
- ``mean_k``: Number of nearest neighbors to analyze for each point (default: 20). Higher values provide more robust statistics but increase computation time.
- ``std_dev_mul``: Standard deviation multiplier threshold (default: 2.0). Lower values remove more points; higher values are more permissive.
- ``input_layer``: Source point cloud layer to filter (default: ``raw``).
- ``output_layer_inliers``: Destination layer for filtered inlier points.
- ``output_layer_outliers``: Optional destination layer for detected outlier points (useful for debugging).
- ``use_tsl_robin_map``: Use optimized hash map for voxel storage (default: true, recommended for performance).

**Use cases:**

- Removing sensor noise and spurious measurements from lidar scans
- Cleaning point clouds before map building or registration
- Preprocessing for downstream algorithms sensitive to outliers
- Real-time filtering where computational efficiency is critical

.. dropdown:: YAML configuration example
    :icon: code

    .. code-block:: yaml

        class_name: mp2p_icp_filters::FilterVoxelSOR
        params:
          input_layer: 'raw'
          output_layer_inliers: 'filtered'
          output_layer_outliers: 'outliers'  # optional
          voxel_size: 2.0          # meters
          mean_k: 20               # neighbors to consider
          std_dev_mul: 2.0         # threshold sensitivity
          use_tsl_robin_map: true  # performance optimization

.. dropdown:: C++ API example
    :icon: code

    .. code-block:: cpp

        #include <mp2p_icp_filters/FilterVoxelSOR.h>

        // Create and configure filter
        auto filter = mp2p_icp_filters::FilterVoxelSOR::Create();
        filter->params.input_layer = "raw";
        filter->params.output_layer_inliers = "clean";
        filter->params.voxel_size = 1.5f;
        filter->params.mean_k = 25;
        filter->params.std_dev_mul = 2.5;

        // Apply filter to metric map
        mp2p_icp::metric_map_t map;
        // ... populate map with point cloud data ...
        filter->filter(map);

        // Access filtered results
        auto clean_cloud = map.point_layer("clean");


**Performance notes:** The voxel-based approach provides substantial speedup over global SOR, especially for large point clouds (>1M points).
Typical speedup factors range from 5-20× depending on point cloud density and voxel size. The ``use_tsl_robin_map`` option enables
further optimization using a high-performance hash map implementation.

|

---

Generators
----------

**Generators** are the first stage of a pipeline: they convert each raw sensor observation into
one or more map layers, on which the filters above then operate. They are listed in the
``generators:`` section of :ref:`sm2mm pipelines <sm2mm_pipelines>` and of MOLA-LO pipelines.
If none is given, a default ``mp2p_icp_filters::Generator`` is used.

``mp2p_icp_filters::Generator``
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

**Description**: Inserts each observation into a map layer: by default a point cloud of class
``default_pointcloud_class``, or any other metric map class given in ``metric_map_definition``.

**Parameters**:

* **target\_layer** (:cpp:type:`std::string`, default: ``raw``): The layer to insert the observation into.

* **metric\_map\_definition** (YAML map, optional): The class and parameters of a custom metric map
  layer (e.g. a voxel map or an occupancy grid). Numeric values may be formulas written as ``$f{expr}``.
  Alternatively, **metric\_map\_definition\_ini\_file** points to an external ``.ini`` file.

* **process\_class\_names\_regex** (:cpp:type:`std::string`, default: ``.*``): Only observations of matching
  C++ classes are processed, e.g. ``mrpt::obs::CObservation2DRangeScan``.

* **process\_sensor\_labels\_regex** (:cpp:type:`std::string`, default: ``.*``): Only observations with matching
  sensor labels are processed, e.g. ``lidar_.*``.

* **throw\_on\_unhandled\_observation\_class** (``bool``, default: ``false``): Throw instead of ignoring
  observations that cannot be converted.

* **generate\_view\_vector** (``bool``, default: ``true``): Add the ``view_x``, ``view_y``, ``view_z`` fields
  (unit vector from each point towards the sensor) to generic point cloud layers.

* **default\_pointcloud\_class** (:cpp:type:`std::string`, default: ``mrpt::maps::CGenericPointsMap``): Class of
  the layer generated from point cloud observations. Empty means the class of the observation's own cloud.

* **filterOutPointsAtZero** (``bool``, default: ``false``): Discard points at :math:`(0,0,0)`, typical of
  invalid returns in organized LiDAR clouds.

.. code-block:: yaml

    generators:
      - class_name: mp2p_icp_filters::Generator
        params:
          target_layer: 'raw'
          process_sensor_labels_regex: 'lidar'
          filterOutPointsAtZero: true

``mp2p_icp_filters::GeneratorEdgesFromCurvature``
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

**Description**: Extracts edge points from organized LiDAR scans (``mrpt::obs::CObservationRotatingScan``):
points whose two neighbors along the same ring are far from forming a straight line. Accepts all the
parameters of ``Generator``, plus:

* **max\_cosine** (``float``): A point is an edge if :math:`|\cos \theta| <` ``max_cosine``, with :math:`\theta`
  the angle between the vectors from the point to its two ring neighbors.

* **min\_point\_clearance** (``float``, default: ``0.10``): Points closer than this distance [m] to either
  neighbor are not evaluated.

``mp2p_icp_filters::GeneratorEdgesFromRangeImage``
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

**Description**: Extracts edge points from range images (organized LiDAR scans and 3D range cameras):
points whose range departs from the local trend of range differences along the row. Accepts all the
parameters of ``Generator``, plus:

* **score\_threshold** (``int``): Minimum score (squared deviation from the local range trend, normalized by
  its variance) for a point to be an edge.

* **planes\_target\_layer** (:cpp:type:`std::string`): Layer for the plane points, for 3D range cameras.
  May be empty.
