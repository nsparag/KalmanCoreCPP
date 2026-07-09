
// ============================================================
// KalmanCoreCPP - KITTI case study
// ------------------------------------------------------------
// File     : KittiLabelReader.hpp
// Purpose  : Parse KITTI tracking label_02 files and extract the
//            3D location track of a chosen object.
//
// KITTI tracking label rows have 17 space-separated columns.
// This reader extracts the (frame, x, y, z) of a specific
// object type and track id.
// ============================================================

#pragma once

#include <string>
#include <vector>

namespace kalmancore::kitti
{

/// One ground-truth observation of a tracked object in a frame.
struct Observation
{
    int frame   = 0;    // Frame index (1-based)
    double x    = 0;    // 3D x position in camera coordinates (meters)
    double y    = 0;    // 3D y position in camera coordinates (meters)
    double z    = 0;    // 3D z position in camera coordinates (meters)
};

class KittiLabelReader
{

public:
    /// Read the full track of one object from a label file.
    ///
    /// @param path      Path to a KITTI label file (e.g. 0000.txt).
    /// @param type      Object type to select (e.g. "Car").
    /// @param trackId   Track id to select (must be >= 0).
    /// @return          Observations ordered by increasing frame.
    ///
    /// @throws std::runtime_error   if the file cannot be opened.
    /// @throws std::invalid_argument if trackId < 0.
    ///
    /// Rows of type "DontCare" or with track id < 0 are skipped.
    static std::vector<Observation> readTrack(const std::string& path,
                                              const std::string& type,
                                              int trackId);
    
    /// List all valid (type, track id) pairs available in a file,
    /// with the number of frames each spans. Useful for choosing a
    /// good demo target.
    ///
    /// @param path   Path to a KITTI label file.
    /// @return       Human-readable summary lines.
    ///
    /// @throws std::runtime_error if the file cannot be opened.

    static std::vector<std::string> summarizeTracks(const std::string& path);

};

}// namespace kalmancore::kitti