#include <Eigen/Geometry>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;

static Cloud::Ptr read_points(const char* path, float voxel) {
    auto points = pcl::make_shared<Cloud>();
    std::ifstream input(path, std::ios::binary);
    float xyz[3];
    while (input.read(reinterpret_cast<char*>(xyz), sizeof(xyz))) {
        if (std::isfinite(xyz[0]) && std::isfinite(xyz[1]) && std::isfinite(xyz[2])) {
            points->emplace_back(xyz[0], xyz[1], xyz[2]);
        }
    }
    if (points->empty()) throw std::runtime_error(path);
    auto downsampled = pcl::make_shared<Cloud>();
    pcl::VoxelGrid<Point> filter;
    filter.setInputCloud(points);
    filter.setLeafSize(voxel, voxel, voxel);
    filter.filter(*downsampled);
    return downsampled;
}

struct Metrics {
    float overlap = 0;
    float tight_overlap = 0;
    float median = 0;
    float score = 0;
};

static Metrics evaluate(const Cloud& source, const Eigen::Matrix4f& pose, const pcl::KdTreeFLANN<Point>& tree) {
    std::vector<float> distances;
    std::vector<int> indices(1);
    std::vector<float> squared(1);
    for (const auto& point : source) {
        Eigen::Vector3f position = pose.block<3, 3>(0, 0) * point.getVector3fMap() + pose.block<3, 1>(0, 3);
        const float elevation = std::atan2(position.z(), position.head<2>().norm());
        if (elevation < -0.145f || elevation > 0.91f) continue;
        if (tree.nearestKSearch(Point(position.x(), position.y(), position.z()), 1, indices, squared)) {
            distances.push_back(std::sqrt(squared.front()));
        }
    }
    Metrics result;
    if (distances.size() < source.size() * 0.35) return result;
    std::sort(distances.begin(), distances.end());
    result.overlap = float(std::lower_bound(distances.begin(), distances.end(), 0.12f) - distances.begin()) / source.size();
    result.tight_overlap = float(std::lower_bound(distances.begin(), distances.end(), 0.06f) - distances.begin()) / source.size();
    result.median = distances[distances.size() / 2];
    result.score = 0.4f * result.overlap + 0.6f * result.tight_overlap;
    return result;
}

struct Candidate {
    Eigen::Matrix4f pose;
    Metrics training;
    Metrics validation;
};

int main(int argc, char** argv) try {
    if (argc != 4) throw std::runtime_error("usage: probe-alignment camera.f32 train.f32 validation.f32");
    auto source = read_points(argv[1], 0.07f);
    auto target = read_points(argv[2], 0.065f);
    auto validation = read_points(argv[3], 0.065f);
    pcl::KdTreeFLANN<Point> train_tree;
    pcl::KdTreeFLANN<Point> validation_tree;
    train_tree.setInputCloud(target);
    validation_tree.setInputCloud(validation);

    pcl::IterativeClosestPoint<Point, Point> registration;
    registration.setInputSource(source);
    registration.setInputTarget(target);
    registration.setMaximumIterations(31);
    registration.setMaxCorrespondenceDistance(0.31);
    registration.setTransformationEpsilon(1e-6);
    registration.setEuclideanFitnessEpsilon(1e-6);

    Eigen::Matrix3f neutral;
    neutral << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    const float radians = std::acos(-1.0f) / 180.0f;
    std::vector<Candidate> candidates;
    for (int yaw = 0; yaw < 360; yaw += 15) {
        for (int pitch : {-25, 0, 25}) {
            Eigen::Matrix4f seed = Eigen::Matrix4f::Identity();
            seed.block<3, 3>(0, 0) = Eigen::AngleAxisf(yaw * radians, Eigen::Vector3f::UnitZ()).toRotationMatrix()
                                    * Eigen::AngleAxisf(pitch * radians, Eigen::Vector3f::UnitY()).toRotationMatrix() * neutral;
            Cloud aligned;
            registration.align(aligned, seed);
            if (!registration.hasConverged()) continue;
            auto pose = registration.getFinalTransformation();
            if (!pose.allFinite() || pose.block<3, 1>(0, 3).norm() > 0.70f) continue;
            const auto quality = evaluate(*source, pose, train_tree);
            auto held_out = evaluate(*source, pose, validation_tree);
            candidates.push_back({pose, quality, held_out});
        }
    }

    if (candidates.empty()) {
        std::cout << "No pose met the search's compact-rig constraint. Source=" << source->size()
                  << " target=" << target->size() << " held-out=" << validation->size() << '\n';
        return 3;
    }
    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) {
        return a.validation.score + a.training.score > b.validation.score + b.training.score;
    });
    std::cout << "Sampled camera points=" << source->size() << ", training rays=" << target->size()
              << ", independently captured validation rays=" << validation->size()
              << ", converged compact candidates=" << candidates.size() << '\n';
    std::vector<Candidate> distinct;
    for (const auto& candidate : candidates) {
        const auto similar = std::any_of(distinct.begin(), distinct.end(), [&](const Candidate& previous) {
            const auto delta = (previous.pose.block<3, 1>(0, 3) - candidate.pose.block<3, 1>(0, 3)).norm();
            const Eigen::Matrix3f rotation = previous.pose.block<3, 3>(0, 0).transpose() * candidate.pose.block<3, 3>(0, 0);
            const float angle = Eigen::AngleAxisf(rotation).angle();
            return delta < 0.12f && angle < 7.0f * radians;
        });
        if (similar) continue;
        distinct.push_back(candidate);
        std::cout << std::fixed << std::setprecision(4)
                  << "Candidate " << distinct.size()
                  << ": training overlap at 6/12 cm " << candidate.training.tight_overlap << '/' << candidate.training.overlap
                  << "; held-out overlap at 6/12 cm " << candidate.validation.tight_overlap << '/' << candidate.validation.overlap
                  << "; held-out median NN m " << candidate.validation.median << '\n'
                  << candidate.pose << '\n';
        if (distinct.size() == 4) break;
    }
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
