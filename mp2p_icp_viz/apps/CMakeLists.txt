# Shared Dear ImGui application shell (used by both apps below):
add_subdirectory(imgui_app_common)

# Point density images (used by mm-render and mm-viewer):
add_subdirectory(density_projection)

# Apps:
add_subdirectory(icp-log-viewer)
add_subdirectory(mm-render)
add_subdirectory(mm-viewer)
