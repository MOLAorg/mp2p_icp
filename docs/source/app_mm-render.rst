.. _app_mm-render:

===============================
Application: ``mm-render``
===============================

CLI tool to render the layers of a metric map file (``.mm``) into an image file
(``.png``, ``.jpg``), off-screen and without any GUI: a 3D view, or a
:ref:`projection of the point density <mm-render_density>` from above or from a side. It is intended for scripted
generation of figures for papers, slides or documentation, with an exactly
reproducible camera.

In the 3D view, each layer is rendered with its own visualization method, so any map type works:
point clouds, voxel maps, NDT, TSDF meshes, grid maps, etc. Voxel maps are drawn as
occupied voxels colored by height. Custom map types from ``libmola_metric_maps.so``
are supported, since that plugin is always loaded if available.

The camera of the 3D view orbits around a target point, with the same azimuth / elevation / distance
convention as :ref:`mm-viewer <app_mm-viewer>`. If ``--target`` or ``--distance``
are not given, they are chosen to frame the bounding box of the rendered layers.

Usage
-----

.. code-block:: bash

    Usage: mm-render [OPTIONS] input

    Positionals:
      input TEXT REQUIRED         Load this metric map file (*.mm)

    Options:
      -h,--help                   Print this help message and exit
      -o,--output TEXT REQUIRED   Output image file (*.png, *.jpg)
      -y,--layers TEXT ...        Comma-separated list of layers to render (default: all layers)
      -l,--load-plugins TEXT      One or more (comma separated) *.so files to load as plugins. libmola_metric_maps.so is always tried.
      --width UINT [1920]         Image width, in pixels
      --height UINT [1080]        Image height, in pixels
      --azimuth FLOAT             Camera azimuth, in degrees (default: -45). With --density, direction of the image horizontal axis in the XY plane, from +X towards +Y (default: 0)
      --elevation FLOAT [35]      Camera elevation, in degrees
      --distance FLOAT            Camera distance to the target point, in meters (default: fit the layers bounding box)
      --target FLOAT x 3          Camera target point 'x,y,z', in meters (default: center of the layers bounding box)
      --fov FLOAT:FLOAT in [0 - 179] [45]
                                  Vertical field of view, in degrees (up to 179). Use 0 for orthographic
      --background TEXT [FFFFFF]  Background color, as a hex RRGGBB string
      --colormap TEXT:{jet,hot,gray}
                                  Recolor points and voxels with this colormap, by height or by --colormap-field (default: keep the layer colors; voxel maps use 'jet')
      --colormap-field TEXT [z]   With --colormap, the point field to color point clouds by, e.g. 'intensity' or a field added by a pipeline (voxel maps are always colored by height)
      --colormap-outliers FLOAT:FLOAT in [0 - 0.25] [0.005]
                                  With --colormap, fraction of the lowest and of the highest points left out when fitting the colormap to the point values, so a few stray points do not squeeze the rest into one color (0: use the full range)
      --point-size FLOAT [1]      Point size, in pixels
      --ssao                      Enable screen-space ambient occlusion
      --density TEXT:{top,side}   Instead of a 3D view, draw the density of the points projected onto the horizontal plane ('top') or onto a vertical one ('side'), one pixel per cell
      --cell FLOAT [0.02]         With --density, size of the cells, in meters
      --z-range FLOAT x 2         With --density, keep only points with a height in 'min,max'
      --section FLOAT x 2         With --density side, keep only a vertical slab parallel to the image, 'depth,thickness'. The depth is the coordinate perpendicular to the image: Y for azimuth 0
      --h-range FLOAT x 2         With --density, keep only points with an image horizontal coordinate in 'min,max'
      --v-range FLOAT x 2         With --density, keep only points with an image vertical coordinate in 'min,max'
      --vertical-exaggeration FLOAT [1]
                                  With --density side, factor to enlarge the vertical axis


Example usage
=============

Render all layers with an automatic camera:

.. code-block:: bash

    mm-render myMap.mm -o map.png

Render one point cloud layer, recolored by height, with bigger points:

.. code-block:: bash

    mm-render myMap.mm -y points -o points.png --colormap jet --point-size 2.5

Render a map from above, colored by the place of each keyframe (a ``place`` field added in
:ref:`sm2mm <sm2mm_keyframe_variables>`), with the full range of place ids:

.. code-block:: bash

    mm-render places.mm -o places.png --elevation 90 --colormap jet --colormap-field place --colormap-outliers 0

Render several layers of the same map from a fixed camera, so all images can be
compared side by side (e.g. maps generated with :ref:`sm2mm <app_sm2mm>` from a
pipeline with ``CVoxelMap``, ``mola::TSDF`` and ``mola::NDT`` layers):

.. code-block:: bash

    CAM="--azimuth -110 --elevation 38 --distance 46 --target 1,31,0 --fov 40"
    for ly in voxels tsdf ndt; do
      mm-render map.mm -y $ly -o render_$ly.png --width 2400 --height 1500 $CAM --ssao
    done

Top view with an orthographic camera:

.. code-block:: bash

    mm-render myMap.mm -o top.png --elevation 90 --fov 0

.. _mm-render_density:

Point density projections
=========================

With ``--density``, the image is the same as that of the **Density projection** window of
:ref:`mm-viewer <app_mm-viewer>`: a 2D histogram of the points of the given layers, darker where
denser. Seen from above, a map looks like a floor plan; from a side, sloping floors and doubled
or thick surfaces are easy to spot.

Floor plan, with the walls turned to the image axes:

.. code-block:: bash

    mm-render myMap.mm -o plan.png --density top --azimuth 25 --cell 0.05

Side view (XZ plane), and a section 2 m thick of the plane YZ at x=10 m (with an azimuth of 90
degrees the depth coordinate is -X):

.. code-block:: bash

    mm-render myMap.mm -o side.png --density side
    mm-render myMap.mm -o section.png --density side --azimuth 90 --section=-10,2 --z-range=-1,8

The program prints the pixel size and the coordinates of the top-left corner of the image, in
meters, to add axes or a scale bar to a figure. The image is limited to 8192 pixels per side and
16.7 Mpixels: a larger one gets larger cells. A few stray points far away can make that happen,
so limit the image with ``--h-range`` and ``--v-range``.

Only layers with points can be drawn this way, i.e. point clouds and maps made of the clouds of
keyframes: the others are skipped. The options of the 3D camera cannot be used together with
``--density``.

.. note::

   3D rendering uses an off-screen OpenGL context (EGL), so it works on headless machines
   and over SSH, as long as an OpenGL driver (or Mesa's software renderer) is available.
