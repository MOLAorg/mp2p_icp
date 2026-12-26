/* -------------------------------------------------------------------------
 *  A repertory of multi primitive-to-primitive (MP2P) ICP algorithms in C++
 * Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria
 * See COPYING for license information.
 * ------------------------------------------------------------------------- */

/**
 * @file   mm-viewer/DensityView.h
 * @brief  "Density" window: point density projection of the visible layers
 */
#pragma once

#include <density_projection/DensityProjection.h>
#include <imgui.h>
#include <imgui_app_common/AsyncTask.h>
#include <imgui_app_common/SimpleFileDialog.h>
#include <mp2p_icp/metricmap.h>
#include <mrpt/config/CConfigFileBase.h>
#include <mrpt/imgui/CImGuiImageView.h>
#include <mrpt/math/TBoundingBox.h>

#include <optional>
#include <string>
#include <vector>

namespace mm_viewer
{
using mp2p_icp_viz::computeDensityProjection;
using mp2p_icp_viz::DensityPlane;
using mp2p_icp_viz::DensityProjection;
using mp2p_icp_viz::DensityProjectionParams;

/** What DensityView::render() needs from the viewer, each frame. */
struct DensityViewInput
{
    /** The map, and the names of its layers to project (the visible ones). */
    const mp2p_icp::metric_map_t* map = nullptr;
    std::vector<std::string>      layers;

    /** Changes every time the map is replaced. */
    int mapGeneration = 0;

    /** Azimuth of the 3D view camera in the map frame [deg], for "From 3D view". */
    float cameraAzimuthDeg = 0;

    /** True while the map is being loaded or its 3D view built: computing waits for it. */
    bool busy = false;

    /** Dock node to place the window into, the first time it is shown (0: none). */
    unsigned int dockId = 0;
};

/** Window with the point density projection of the map (see computeDensityProjection()).
 *  The image is computed on a background thread, only when its inputs change. */
class DensityView
{
   public:
    /** Whether the window is open. */
    bool visible = false;

    /** Opens the window and brings it to the front. */
    void show();

    /** Draws the window, if visible. Call once per frame. */
    void render(const DensityViewInput& in);

    void loadSettings(const mrpt::config::CConfigFileBase& cfg);
    void saveSettings(mrpt::config::CConfigFileBase& cfg) const;

   private:
    struct Request
    {
        DensityProjectionParams  params;
        int                      mapGeneration = -1;
        std::vector<std::string> layers;

        bool operator==(const Request& o) const
        {
            return params == o.params && mapGeneration == o.mapGeneration && layers == o.layers;
        }
        bool operator!=(const Request& o) const { return !(*this == o); }
    };

    static constexpr float kDefaultCellCm = 2.0f;

    // Options:
    int         planeIdx_         = static_cast<int>(DensityPlane::Side);
    float       azimuthDeg_       = 0.0f;
    float       cellCm_           = kDefaultCellCm;
    float       exaggeration_     = 1.0f;
    bool        limitZ_           = false;
    float       zRange_[2]        = {0.0f, 0.0f};
    bool        section_          = false;
    float       sectionCenter_    = 0.0f;
    float       sectionThickness_ = 1.0f;
    std::string refHeights_;

    bool focusRequested_   = false;
    int  rangesGeneration_ = -1;  //!< map generation the ranges were set for

    /** Bounding box of the input points of the last result, for the range controls. */
    std::optional<mrpt::math::TBoundingBoxf> bounds_;

    struct TaskResult
    {
        DensityProjection projection;
        double            seconds = 0;  //!< computation time
        std::string       error;  //!< empty on success
    };

    mp2p_icp_viz::AsyncTask<TaskResult> task_;
    std::optional<Request>              requested_;  //!< of the running or last task
    DensityProjection                   shown_;
    DensityProjectionParams             shownParams_;  //!< of shown_
    double                              shownSeconds_ = 0;  //!< computation time of shown_
    std::string                         taskError_;  //!< of the last task, if it failed
    mrpt::imgui::CImGuiImageView        imageView_;

    mp2p_icp_viz::SimpleFileDialog saveDialog_;
    mrpt::img::CImage              toSave_;  //!< shallow copy of the image shown at Save PNG
    std::string                    statusMsg_;

    [[nodiscard]] DensityProjectionParams currentParams() const;
    void                                  resetRanges();
    void                                  updateImage(const DensityViewInput& in);
    void                                  renderControls(const DensityViewInput& in);
    void                                  renderImage();
    void drawReferenceHeights(const ImVec2& p0, const ImVec2& size);
};

}  // namespace mm_viewer
