/* -------------------------------------------------------------------------
 *  A repertory of multi primitive-to-primitive (MP2P) ICP algorithms in C++
 * Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria
 * See COPYING for license information.
 * ------------------------------------------------------------------------- */

/**
 * @file   mm-viewer/DensityView.cpp
 * @brief  "Density" window: point density projection of the visible layers
 */

#include "DensityView.h"

#include <IconsMaterialSymbols.h>
#include <imgui.h>
#include <imgui_internal.h>  // ImGuiWindow, to draw over the image view
#include <imgui_stdlib.h>  // ImGui::InputText(std::string*)
#include <mrpt/core/bits_math.h>
#include <mrpt/core/format.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/system/string_utils.h>  // unitsFormat()

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <sstream>
#include <system_error>

namespace mm_viewer
{
namespace
{
// Title with a stable "###" ID, as the other mm-viewer windows:
constexpr const char* WIN_DENSITY = ICON_MS_BLUR_ON " Density###Density";

constexpr const char* CFG_SECTION = "density";

/** Numbers in a list separated by commas and/or spaces. Other tokens are ignored. */
std::vector<double> parseNumberList(const std::string& s)
{
    std::string str = s;
    std::replace(str.begin(), str.end(), ',', ' ');
    std::istringstream  iss(str);
    std::vector<double> out;
    std::string         tok;
    while (iss >> tok)
    {
        try
        {
            size_t       used = 0;
            const double x    = std::stod(tok, &used);
            if (used == tok.size() && std::isfinite(x))
            {
                out.push_back(x);
            }
        }
        catch (const std::exception&)
        {
            // not a number
        }
    }
    return out;
}

/** Wraps an angle to [-180, 180) degrees. */
float wrapDegrees(float a)
{
    float r = std::fmod(a + 180.0f, 360.0f);
    if (r < 0)
    {
        r += 360.0f;
    }
    return r - 180.0f;
}

/** `v` clamped to [lo, hi], or `def` if it is not a number (ImGui text input and std::clamp let
 *  NaN through). */
float clampOr(float v, float lo, float hi, float def)
{
    if (std::isnan(v))
    {
        return def;
    }
    return std::clamp(v, lo, hi);
}

/** Range of the depth coordinate (see DensityProjectionParams) over the corners of `bb`. */
std::pair<float, float> depthBounds(const mrpt::math::TBoundingBoxf& bb, float azimuthDeg)
{
    const float sa = std::sin(mrpt::DEG2RAD(azimuthDeg));
    const float ca = std::cos(mrpt::DEG2RAD(azimuthDeg));
    float       lo = std::numeric_limits<float>::max();
    float       hi = std::numeric_limits<float>::lowest();
    for (const float x : {bb.min.x, bb.max.x})
    {
        for (const float y : {bb.min.y, bb.max.y})
        {
            const float d = -sa * x + ca * y;
            lo            = std::min(lo, d);
            hi            = std::max(hi, d);
        }
    }
    return {lo, hi};
}
}  // namespace

void DensityView::show()
{
    visible         = true;
    focusRequested_ = true;
}

DensityProjectionParams DensityView::currentParams() const
{
    DensityProjectionParams p;
    p.plane =
        planeIdx_ == static_cast<int>(DensityPlane::Top) ? DensityPlane::Top : DensityPlane::Side;
    p.azimuthDeg = azimuthDeg_;
    p.cellSize   = 0.01 * static_cast<double>(cellCm_);
    if (limitZ_)
    {
        p.zRange = std::make_pair(
            static_cast<double>(std::min(zRange_[0], zRange_[1])),
            static_cast<double>(std::max(zRange_[0], zRange_[1])));
    }
    if (p.plane == DensityPlane::Side)
    {
        p.verticalExaggeration = exaggeration_;
        if (section_)
        {
            const double half = 0.5 * static_cast<double>(sectionThickness_);
            p.depthRange      = std::make_pair(sectionCenter_ - half, sectionCenter_ + half);
        }
    }
    return p;
}

void DensityView::resetRanges()
{
    zRange_[0]          = bounds_->min.z;
    zRange_[1]          = bounds_->max.z;
    const auto [lo, hi] = depthBounds(*bounds_, azimuthDeg_);
    sectionCenter_      = 0.5f * (lo + hi);
}

void DensityView::updateImage(const DensityViewInput& in)
{
    auto res = task_.poll();
    if (res)
    {
        taskError_ = res->error;
    }
    // On errors, the previous image is kept:
    if (res && taskError_.empty())
    {
        shown_        = std::move(res->projection);
        shownSeconds_ = res->seconds;
        shownParams_  = requested_->params;
        if (shown_.inputBounds)
        {
            bounds_ = shown_.inputBounds;
            // The ranges of a new map start covering all of it:
            if (rangesGeneration_ != requested_->mapGeneration)
            {
                rangesGeneration_ = requested_->mapGeneration;
                resetRanges();
            }
        }
        if (shown_.image.isEmpty())
        {
            imageView_.clear();
        }
        else
        {
            imageView_.setImage(shown_.image);
        }
    }

    if (task_.isRunning() || in.busy || !in.map)
    {
        return;
    }

    Request req;
    req.params        = currentParams();
    req.mapGeneration = in.mapGeneration;
    req.layers        = in.layers;
    if (requested_ && *requested_ == req)
    {
        return;  // up to date
    }
    requested_ = req;

    // Shares the (immutable, once loaded) layers, so it is cheap and safe to read from the
    // background thread even if the viewer replaces its map meanwhile.
    std::vector<mrpt::maps::CMetricMap::Ptr> layers;
    for (const auto& name : req.layers)
    {
        if (const auto it = in.map->layers.find(name); it != in.map->layers.end() && it->second)
        {
            layers.push_back(it->second);
        }
    }

    const auto work = [layers, params = req.params]()
    {
        TaskResult r;
        try
        {
            const auto t0 = std::chrono::steady_clock::now();

            std::vector<const mrpt::maps::CPointsMap*> clouds;
            for (const auto& layer : layers)
            {
                if (const auto* pc = mp2p_icp::MapToPointsMapView(*layer); pc)
                {
                    clouds.push_back(pc);
                }
            }
            r.projection = computeDensityProjection(clouds, params);
            r.seconds =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        }
        catch (const std::exception& e)
        {
            r.error = e.what();
            std::cerr << "[mm-viewer] Error computing the density projection: " << r.error
                      << std::endl;
        }
        return r;
    };
    try
    {
        task_.start(work);
    }
    catch (const std::system_error& e)
    {
        // No thread for the task: reported as a computation error.
        taskError_ = e.what();
    }
}

void DensityView::renderControls(const DensityViewInput& in)
{
    const bool side = planeIdx_ == static_cast<int>(DensityPlane::Side);

    ImGui::RadioButton("Top (XY)", &planeIdx_, static_cast<int>(DensityPlane::Top));
    ImGui::SameLine();
    ImGui::RadioButton("Side (Z up)", &planeIdx_, static_cast<int>(DensityPlane::Side));
    ImGui::SameLine();
    ImGui::SetNextItemWidth(160);
    ImGui::SliderFloat("Azimuth [deg]", &azimuthDeg_, -180.0f, 180.0f, "%.1f");
    // A typed angle out of range is wrapped, not clamped (270 is -90); inf wraps to NaN:
    if (azimuthDeg_ < -180.0f || azimuthDeg_ > 180.0f)
    {
        azimuthDeg_ = wrapDegrees(azimuthDeg_);
    }
    azimuthDeg_ = clampOr(azimuthDeg_, -180.0f, 180.0f, 0.0f);
    ImGui::SetItemTooltip(
        "Direction of the image horizontal axis in the XY plane: 0 is +X, 90 is +Y.\n"
        "Side view: 0 shows the XZ plane, 90 the YZ plane.");
    if (side)
    {
        ImGui::SameLine();
        if (ImGui::Button("XZ"))
        {
            azimuthDeg_ = 0.0f;
        }
        ImGui::SameLine();
        if (ImGui::Button("YZ"))
        {
            azimuthDeg_ = 90.0f;
        }
    }
    ImGui::SameLine();
    if (ImGui::Button(ICON_MS_3D_ROTATION " From 3D view"))
    {
        // The horizontal screen axis of the 3D view is 90 deg away from its camera azimuth:
        azimuthDeg_ = wrapDegrees(in.cameraAzimuthDeg + 90.0f);
    }
    ImGui::SetItemTooltip("Use the horizontal axis of the 3D view");

    ImGui::SetNextItemWidth(120);
    ImGui::SliderFloat(
        "Cell [cm]", &cellCm_, 0.5f, 50.0f, "%.1f",
        ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);
    cellCm_ = clampOr(cellCm_, 0.5f, 50.0f, kDefaultCellCm);
    ImGui::SetItemTooltip("Histogram cell size. Grown if the image would be too large.");
    if (side)
    {
        ImGui::SameLine();
        ImGui::SetNextItemWidth(120);
        ImGui::SliderFloat(
            "Vertical exaggeration", &exaggeration_, 1.0f, 20.0f, "x%.1f",
            ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);
        exaggeration_ = clampOr(exaggeration_, 1.0f, 20.0f, 1.0f);
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(shown_.image.isEmpty());
    if (ImGui::Button(ICON_MS_SAVE_AS " Save PNG..."))
    {
        // New projections may replace the shown image while the dialog is open: keep this one.
        toSave_ = shown_.image;
        saveDialog_.open(
            mp2p_icp_viz::SimpleFileDialog::Mode::Save, {{"png", "PNG images (*.png)"}},
            "Save density image");
    }
    ImGui::EndDisabled();
    ImGui::SetItemTooltip("Save the density image, one pixel per cell");

    // The ranges are set to cover each new map when its first projection arrives, so they can only
    // be edited after that:
    const bool rangesReady = rangesGeneration_ == in.mapGeneration;
    ImGui::BeginDisabled(!rangesReady);

    const float zSpan = bounds_ ? std::max(1e-3f, bounds_->max.z - bounds_->min.z) : 10.0f;
    ImGui::Checkbox("Z range", &limitZ_);
    ImGui::SameLine();
    ImGui::BeginDisabled(!limitZ_);
    ImGui::SetNextItemWidth(220);
    ImGui::DragFloatRange2(
        "##zRange", &zRange_[0], &zRange_[1], zSpan / 500.0f, 0.0f, 0.0f, "%.2f m", "%.2f m");
    ImGui::EndDisabled();
    ImGui::SetItemTooltip("Only points within this range of heights");

    if (side)
    {
        auto dRange = std::make_pair(sectionCenter_ - 10.0f, sectionCenter_ + 10.0f);
        if (bounds_)
        {
            // The depth range of the map changes with the azimuth: keep the section within it.
            dRange         = depthBounds(*bounds_, azimuthDeg_);
            sectionCenter_ = std::clamp(sectionCenter_, dRange.first, dRange.second);
        }
        ImGui::SameLine();
        ImGui::Checkbox("Section", &section_);
        ImGui::SetItemTooltip(
            "Only points within a slab parallel to the image, at the given depth\n"
            "(coordinate perpendicular to the image)");
        ImGui::SameLine();
        ImGui::BeginDisabled(!section_);
        ImGui::SetNextItemWidth(160);
        ImGui::SliderFloat(
            "##sectionCenter", &sectionCenter_, dRange.first, dRange.second, "depth %.2f m");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(140);
        ImGui::DragFloat(
            "##sectionThickness", &sectionThickness_, 0.01f, 0.01f, 1e4f, "thickness %.2f m",
            ImGuiSliderFlags_AlwaysClamp);
        ImGui::EndDisabled();
    }
    ImGui::EndDisabled();  // rangesReady

    if (side)
    {
        ImGui::SetNextItemWidth(220);
        ImGui::InputTextWithHint("Reference heights [m]", "e.g. 0, 2.9, 5.8", &refHeights_);
        ImGui::SetItemTooltip("Heights drawn as thin red lines, separated by commas");
    }

    // Status line:
    if (task_.isRunning())
    {
        const float alpha =
            0.25f + 0.75f * 0.5f * (1.0f + std::sin(static_cast<float>(ImGui::GetTime()) * 6.0f));
        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, alpha), "Computing...");
        ImGui::SameLine();
    }
    if (!shown_.image.isEmpty())
    {
        std::string cell = mrpt::format("%.1f cm", 100.0 * shown_.cellH);
        if (shown_.cellV != shown_.cellH)
        {
            cell += mrpt::format(" x %.2f cm", 100.0 * shown_.cellV);
        }
        if (shown_.cellH > shownParams_.cellSize * (1.0 + 1e-6))
        {
            cell += " (grown to fit)";
        }
        ImGui::Text(
            "%s points | %d x %d px | cell %s | %.2f s",
            mrpt::system::unitsFormat(static_cast<double>(shown_.numPoints), 2, false).c_str(),
            shown_.width(), shown_.height(), cell.c_str(), shownSeconds_);
    }
    else if (requested_ && !task_.isRunning() && taskError_.empty())
    {
        ImGui::TextDisabled("No points within the ranges");
    }
    else
    {
        ImGui::NewLine();
    }
    if (!taskError_.empty())
    {
        ImGui::TextColored(
            ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "Error: %s (change any option to retry)",
            taskError_.c_str());
    }
    if (!statusMsg_.empty())
    {
        ImGui::TextUnformatted(statusMsg_.c_str());
    }
}

void DensityView::drawReferenceHeights(const ImVec2& p0, const ImVec2& size)
{
    const auto   heights = parseNumberList(refHeights_);
    ImGuiWindow* parent  = ImGui::GetCurrentWindow();
    if (shown_.image.isEmpty() || shownParams_.plane != DensityPlane::Side || heights.empty() ||
        parent->DC.ChildWindows.empty())
    {
        return;
    }
    // Into the draw list of the image view (the last child window), which is drawn over this one:
    ImDrawList* dl = parent->DC.ChildWindows.back()->DrawList;
    dl->PushClipRect(p0, ImVec2(p0.x + size.x, p0.y + size.y), true);

    const auto& tf    = imageView_.transform();
    const ImU32 color = IM_COL32(0xe0, 0x20, 0x20, 0xff);
    for (const double z : heights)
    {
        const auto row     = static_cast<float>((shown_.vMax - z) / shown_.cellV);
        const auto [x0, y] = tf.imageToWidget(0, row);
        const float x1     = tf.imageToWidget(static_cast<float>(shown_.width()), row).first;
        dl->AddLine(ImVec2(p0.x + x0, p0.y + y), ImVec2(p0.x + x1, p0.y + y), color, 1.0f);
        const std::string label = mrpt::format("z=%.2f", z);
        dl->AddText(
            ImVec2(p0.x + std::max(x0, 0.0f) + 4.0f, p0.y + y - ImGui::GetTextLineHeight()), color,
            label.c_str());
    }
    dl->PopClipRect();
}

void DensityView::renderImage()
{
    const ImVec2 p0          = ImGui::GetCursorScreenPos();
    const ImVec2 avail       = ImGui::GetContentRegionAvail();
    imageView_.showPixelInfo = false;
    imageView_.render("##densityImage");

    drawReferenceHeights(p0, avail);

    if (shown_.image.isEmpty() || !ImGui::IsWindowHovered(ImGuiHoveredFlags_ChildWindows) ||
        !ImGui::IsMouseHoveringRect(p0, ImVec2(p0.x + avail.x, p0.y + avail.y)) ||
        ImGui::IsMouseDown(ImGuiMouseButton_Left))
    {
        return;
    }

    // Coordinates under the mouse:
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    const auto [u, v]  = imageView_.transform().widgetToImage(mouse.x - p0.x, mouse.y - p0.y);
    const int col      = static_cast<int>(std::floor(u));
    const int row      = static_cast<int>(std::floor(v));
    if (col < 0 || row < 0 || col >= shown_.width() || row >= shown_.height())
    {
        return;
    }
    const uint32_t count = shown_.counts
                               [static_cast<size_t>(row) * static_cast<size_t>(shown_.width()) +
                                static_cast<size_t>(col)];
    const double h  = shown_.hMin + static_cast<double>(u) * shown_.cellH;
    const double vv = shown_.vMax - static_cast<double>(v) * shown_.cellV;

    if (shownParams_.plane == DensityPlane::Top)
    {
        const double ca = std::cos(mrpt::DEG2RAD(shownParams_.azimuthDeg));
        const double sa = std::sin(mrpt::DEG2RAD(shownParams_.azimuthDeg));
        ImGui::SetTooltip(
            "x = %.3f m\ny = %.3f m\n%u points", h * ca - vv * sa, h * sa + vv * ca, count);
    }
    else
    {
        const char* hName = shownParams_.azimuthDeg == 0.0    ? "x"
                            : shownParams_.azimuthDeg == 90.0 ? "y"
                                                              : "h";
        ImGui::SetTooltip("%s = %.3f m\nz = %.3f m\n%u points", hName, h, vv, count);
    }
}

void DensityView::render(const DensityViewInput& in)
{
    // At top level, outside the window, so it survives the window being collapsed:
    if (auto path = saveDialog_.render(); path.has_value())
    {
        std::string file = *path;
        if (mrpt::system::extractFileExtension(file).empty())
        {
            file += ".png";
        }
        if (toSave_.isEmpty())
        {
            statusMsg_ = "Nothing to save";
        }
        else
        {
            statusMsg_ = toSave_.saveToFile(file) ? "Saved: " + file : "Error saving: " + file;
        }
    }
    if (!saveDialog_.isOpen() && !toSave_.isEmpty())
    {
        toSave_ = mrpt::img::CImage();  // saved or cancelled: release it
    }

    if (!visible)
    {
        return;
    }

    if (in.dockId != 0)
    {
        ImGui::SetNextWindowDockID(in.dockId, ImGuiCond_FirstUseEver);
    }
    if (focusRequested_)
    {
        ImGui::SetNextWindowFocus();
        focusRequested_ = false;
    }
    if (ImGui::Begin(WIN_DENSITY, &visible))
    {
        renderControls(in);
        updateImage(in);
        renderImage();
    }
    ImGui::End();
}

void DensityView::loadSettings(const mrpt::config::CConfigFileBase& cfg)
{
    visible     = cfg.read_bool(CFG_SECTION, "visible", visible);
    planeIdx_   = std::clamp(cfg.read_int(CFG_SECTION, "plane", planeIdx_), 0, 1);
    azimuthDeg_ = clampOr(
        wrapDegrees(cfg.read_float(CFG_SECTION, "azimuth_deg", azimuthDeg_)), -180.0f, 180.0f,
        0.0f);
    cellCm_ = clampOr(cfg.read_float(CFG_SECTION, "cell_cm", cellCm_), 0.5f, 50.0f, kDefaultCellCm);
    exaggeration_ =
        clampOr(cfg.read_float(CFG_SECTION, "exaggeration", exaggeration_), 1.0f, 20.0f, 1.0f);
    refHeights_ = cfg.read_string(CFG_SECTION, "reference_heights", refHeights_);
}

void DensityView::saveSettings(mrpt::config::CConfigFileBase& cfg) const
{
    cfg.write(CFG_SECTION, "visible", visible);
    cfg.write(CFG_SECTION, "plane", planeIdx_);
    cfg.write(CFG_SECTION, "azimuth_deg", azimuthDeg_);
    cfg.write(CFG_SECTION, "cell_cm", cellCm_);
    cfg.write(CFG_SECTION, "exaggeration", exaggeration_);
    cfg.write(CFG_SECTION, "reference_heights", refHeights_);
}

}  // namespace mm_viewer
