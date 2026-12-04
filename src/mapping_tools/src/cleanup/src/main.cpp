#include "cleanup/cleanup.hpp"
#include "cleanup/io.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

#include "arguments.hpp"
#include "directory.hpp"

namespace {
void usage() {
    std::cout
        << "Usage: clean_map_bundle --in <input> --out <output> [options]\n\n"
        << "Default input: keyframes.txt + clouds/ (local scans and world sensor poses).\n"
        << "  --pcd-frame world|sensor  Read a PCD sequence using sensor VIEWPOINT poses\n"
        << "                           (files sorted by name; input may contain pcd/)\n"
        << "  --lidar-origin x y z     LiDAR origin in local cloud frame (default: 0 0 0)\n"
        << "  --voxel-resolution m     Free-space cell size [0.05, 2] (default: 0.2)\n"
        << "  --raycast-range m        Evidence range, no output crop (default: 20)\n"
        << "  --free-observations n    Free-space confirmation count [1, 1000] (default: 3)\n"
        << "  --threads n              CPU workers [1, 32] (default: 4)\n"
        << "  --map-voxel m            Global map voxel, 0 keeps all points (default: 0.15)\n\n"
        << "Output: clouds/, keyframes.txt, map.pcd, cleanup.txt; no localization descriptors.\n"
        << "Output must be absent or empty and outside input. A fused PCD alone is insufficient.\n";
}
}  // namespace

int main(int argc, char** argv) {
    try {
        std::string input, output, pcd_frame;
        cleanup::Config config;
        double map_voxel = 0.15;
        bool help = false;
        cleanup::cli::Arguments options;
        options.value({"--in", "--input"}, input);
        options.value({"--out", "--output"}, output);
        options.value({"--pcd-frame"}, pcd_frame);
        options.value({"--voxel-resolution"}, config.voxel_resolution);
        options.value({"--raycast-range"}, config.raycast_range);
        options.value({"--free-observations"}, config.free_observations);
        options.value({"--threads"}, config.threads);
        options.value({"--map-voxel"}, map_voxel);
        options.sequence({"--lidar-origin"},
                         {&config.lidar_origin.x(), &config.lidar_origin.y(), &config.lidar_origin.z()},
                         {});
        if (!options.parse(argc, argv, help) || (!help && (input.empty() || output.empty()))) {
            usage();
            return 1;
        }
        if (help) {
            usage();
            return 0;
        }
        cleanup::validateConfig(config);
        if (!std::isfinite(map_voxel) || map_voxel < 0)
            throw std::invalid_argument("map voxel must be finite and nonnegative");
        if (!pcd_frame.empty() && pcd_frame != "world" && pcd_frame != "sensor")
            throw std::invalid_argument("--pcd-frame must be world or sensor");
        cleanup::validateOutputLocation(input, output);
        cleanup::DirectoryTransaction transaction(output);
        std::string error;
        if (!transaction.prepare(&error))
            throw std::runtime_error("cannot prepare output: " + error);
        const auto frames = pcd_frame.empty()
                                ? cleanup::loadBundle(input)
                                : cleanup::loadPcdSequence(input, pcd_frame == "world"
                                                                     ? cleanup::PcdFrame::World
                                                                     : cleanup::PcdFrame::Sensor);
        const auto result = cleanup::cleanFrames(
            frames, config, [](const char* phase, std::size_t done, std::size_t total) {
                if (done == 1 || done == total || done % 100 == 0)
                    std::cout << phase << ' ' << done << '/' << total << '\n';
            });
        const auto staging = transaction.stagingPath().string();
        cleanup::writeBundle(staging, result.frames, map_voxel);
        cleanup::saveReport(staging, config, result);
        if (!transaction.commit(&error))
            throw std::runtime_error("cannot commit output: " + error);
        std::cout << "Wrote cleaned geometry bundle to " << output << ": "
                  << result.statistics.removed_points << '/' << result.statistics.input_points
                  << " points removed, " << result.statistics.unclassified_points
                  << " unknown retained\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Map cleanup failed: " << error.what() << '\n';
        return 1;
    }
}
