.. _app_mm-viewer:

===============================
Application: ``mm-viewer``
===============================

GUI application to visualize metric map files (``.mm``).

Supported input file types
--------------------------

- **Metric map files** (``.mm``): the native mp2p_icp format, containing one or
  more named layers of arbitrary map types.

- **Binary point cloud files** (``.bin``): files containing an externally-stored
  ``mrpt::maps::CGenericPointsMap``-derived object, serialized with MRPT's
  ``CCompressedInputStream`` (supports uncompressed, gzip, and zstandard formats).
  The deserialized cloud is loaded as a single layer named after the file stem.

Usage
-----

.. code-block:: bash

    USAGE:

    mm-viewer  [-s <scene.3dscene>] ...  [-t <trajectory.tum>] [-l
                <foobar.so>] [--] [--version] [-h] <myMap.mm>


    Where:

    -s <scene.3dscene>,  --add-3d-scene <scene.3dscene>  (accepted multiple
        times)
        Adds an extra 3D scene file (*.3dscene) for visualization.

    -t <trajectory.tum>,  --trajectory <trajectory.tum>
        Also draw a trajectory, given by a TUM file trajectory.

    -l <foobar.so>,  --load-plugins <foobar.so>
        One or more (comma separated) *.so files to load as plugins

    --,  --ignore_rest
        Ignores the rest of the labeled arguments following this flag.

    --version
        Displays version information and exits.

    -h,  --help
        Displays usage information and exits.

    <myMap.mm>
        Load this metric map file (``*.mm``) or binary point cloud (``*.bin``)



Measuring distances
-------------------

Press **Measure** in the **Map viewer** panel, then click two points in the 3D view.
Points are picked on the horizontal plane at the height given in the ``Z`` box (default: 0).
The distance (in map units, i.e. meters) is drawn as a double-headed arrow with its length,
and also shown in the panel together with its ``dx``, ``dy`` components. Press ``Esc`` or
the clear button to remove it.

Point density projection
------------------------

**Density projection**, in the **View** panel, opens the **Density** window: an orthographic
projection of the points of the visible layers onto a plane, drawn as a 2D histogram of the
number of points per cell. Dense structures stand out: in a side view, floors and ceilings appear
edge-on as dark horizontal lines and walls perpendicular to the image as vertical lines, so a
tilted or bent map is easy to spot (sloping floors, doubled or thick layers).

.. figure:: imgs/mm-viewer_density_side.png
   :width: 100%

   Side view (YZ plane) of a MOLA map of the Hilti 2022 sequence ``exp14_basement_2``, docked
   below the 3D view, with reference lines at its two floor levels.

- **Top (XY)** projects onto the horizontal plane, **Side (Z up)** onto a vertical plane.
- **Azimuth** is the direction of the image horizontal axis in the XY plane (0: +X, 90: +Y), so
  the side view shows the XZ plane at 0 and the YZ plane at 90 (buttons **XZ** and **YZ**).
  **From 3D view** takes the horizontal axis of the current 3D view. Coordinates are always in
  the map frame, also when the 3D view applies the georeferenced pose.
- **Cell** is the histogram cell size (default: 2 cm). It is grown if the image would exceed 8192
  pixels per side or 16.7 Mpixels in total; the status line shows the cell size used.
- **Vertical exaggeration** (side view) makes the vertical side of the cells that many times smaller.
- **Z range** keeps only the points within a range of heights, e.g. a slab to see a floor plan in
  the top view. **Section** (side view) keeps only the points within a slab parallel to the image,
  given its depth (the coordinate perpendicular to the image) and its thickness.
- **Reference heights** draws thin horizontal lines at the given heights, e.g. ``0, 2.9, 5.8``.
- Hovering the image shows the coordinates under the mouse and the number of points in that cell.
  The mouse wheel zooms, dragging pans and a double click fits the image to the window.
- **Save PNG...** saves the image with one pixel per cell (without the reference lines). To make
  these images from a script, see :ref:`mm-render <mm-render_density>`.

Each cell is shaded as ``1 - min(1, log(1 + n) / P)^0.8``, with ``n`` its number of points and
``P`` the 99.5th percentile of ``log(1 + n)`` over the non-empty cells: white is empty, darker is
denser. The image is computed on background threads, only when its inputs change (the parameters,
the visible layers or the map), so the viewer stays responsive with maps of tens of millions of
points.

.. figure:: imgs/mm-viewer_density_section.png
   :width: 100%

   A 2 m thick vertical section of the Sheldonian Theatre laser scan of the Hilti 2022 dataset
   (62 M points, subsampled), with reference lines.

.. figure:: imgs/mm-viewer_density_top_slab.png
   :width: 60%

   Saved image: top view of the same scan, only points with ``-0.3 < z < 0.7`` m.

Camera fly-by videos
--------------------

The **Travelling** panel defines a camera path from keyframes:

1. Move the camera to a desired view, set the keyframe time (seconds) and press
   **Add current view**. Repeat for each keyframe. Keyframes in the list can be
   selected and then moved to (**Go to**, or double-click), replaced by the current
   view (**Update**), or deleted. **Save path...** / **Load path...** store the path
   as a text file with one ``t x y z azimuth_deg elevation_deg zoom`` line per keyframe.
2. **Play** previews the path in real time. ``Linear`` interpolation moves at constant
   speed between keyframes, while ``Spline`` (Catmull-Rom) passes through all of them
   with smooth velocity. The time slider moves the camera to any point of the path.
3. **Record** renders every frame off-screen at the given size and FPS, and saves them as
   ``frame_000000.png``, ``frame_000001.png``, ... in the chosen folder. Encode them into a
   video with, for example:

   .. code-block:: bash

       ffmpeg -framerate 30 -i mm-viewer-frames/frame_%06d.png -c:v libx264 -pix_fmt yuv420p video.mp4
