// ============================================================
// KalmanCoreCPP - KITTI case study
// ------------------------------------------------------------
// File     : KittiLabelReader.cpp
// Purpose  : Implementation of the KITTI tracking label parser.
// ============================================================

#include <kalmancore/kitti/KittiLabelReader.hpp>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <algorithm>
#include <map>

namespace kalmancore::kitti
{

constexpr int kNumColumns = 17;     // Expected number of columns in a KITTI label row.

// Column indices for the KITTI label format (0-based).
constexpr int kColFrame   = 0;
constexpr int kColTrackId = 1;
constexpr int kColType    = 2;
constexpr int kColLocX    = 13;
constexpr int kColLocY    = 14;
constexpr int kColLocZ    = 15;

/// Split a line into whitespace-separated tokens.
// @param line  Input string to tokenize.
// @return      Vector of tokens.
// @note        This is a simple implementation that does not handle quoted strings or escaped whitespace.
//            It is sufficient for the well-formed KITTI label files.
std::vector<std::string> tokenize(const std::string& line)
{
    std::vector<std::string> tokens;    // Reserve space for efficiency.
    std::istringstream stream(line);    // Use istringstream to read words separated by whitespace.
    std::string tok;                    // Temporary string to hold each token.
    while (stream >> tok) {             // Read until whitespace.
        tokens.push_back(tok);          // Add the token to the vector.
    }

    return tokens;
}


// ------------------------------------------------------------
// readTrack
// ------------------------------------------------------------

std::vector<Observation> KittiLabelReader::readTrack(const std::string& path,
                                           const std::string& type,
                                           int trackId)
{
    if(trackId < 0){
        throw std::invalid_argument("KittiLabelReader::readTrack: trackId must be >= 0.");
    }

    std::ifstream file(path);
    if (!file.is_open()) {
        throw std::runtime_error("KittiLabelReader::readTrack: Could not open file: " + path);
    }

    std::vector<Observation> track;
    std::string line;
    while(std::getline(file, line)){
        if(line.empty()) continue; // Skip empty lines.

        const auto tokens = tokenize(line);
        if(static_cast<int>(tokens.size()) != kNumColumns) continue;  // Skip malformed lines.

        const std::string& rowType = tokens[kColType];
        if(rowType == "DontCare") continue;  // Skip "DontCare" rows
        if(rowType != type) continue;  // Skip rows with different object types.

        const int rowTrackId = std::stoi(tokens[kColTrackId]);
        if(rowTrackId < 0) continue;  // Skip rows with negative track ids.
        if(rowTrackId != trackId) continue;  // Skip rows with different track ids.
        
        Observation obs;
        obs.frame = std::stoi(tokens[kColFrame]);
        obs.x = std::stod(tokens[kColLocX]);
        obs.y = std::stod(tokens[kColLocY]);
        obs.z = std::stod(tokens[kColLocZ]);
        track.push_back(obs);
    }
    return track;
}


std::vector<std::string> KittiLabelReader::summarizeTracks(const std::string& path){
    
    std::ifstream file(path);
    if(!file.is_open()){
        throw std::runtime_error("KittiLabelReader::summarizeTracks: Could not open file: " + path);
    }

    std::map<std::string, int> counts;  // Map to count frames for each (type, trackId) pair.
    std::string line;

    while(std::getline(file, line)){
        if(line.empty()) continue; // Skip empty lines.

        const auto tokens = tokenize(line);
        if(static_cast<int>(tokens.size()) != kNumColumns) continue;  // Skip malformed lines.

        const std::string& rowType = tokens[kColType];
        if(rowType == "DontCare") continue;  // Skip "DontCare" rows

        const int rowTrackId = std::stoi(tokens[kColTrackId]);
        if(rowTrackId < 0) continue;  // Skip rows with negative track ids.

        std::string key = rowType + " (trackId=" + std::to_string(rowTrackId) + ")";
        counts[key]++;  // Increment the count for this (type, trackId) pair.
    }

    std::vector<std::string> summary;
    for(const auto& [key, count] : counts){
        summary.push_back(key + ": " + std::to_string(count) + " frames");
    }

    return summary;
}

}