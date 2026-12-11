#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace fast_lio {

using PoseInformation = Eigen::Matrix<double, 6, 6>;

struct DegeneracyConfig {
    double eig_threshold_trans = 100.0;
    double eig_threshold_rot = 100.0;
};

template <int N>
struct InformationSpectrum {
    Eigen::Matrix<double, N, 1> values = Eigen::Matrix<double, N, 1>::Zero();
    Eigen::Matrix<double, N, 1> weakest = Eigen::Matrix<double, N, 1>::Zero();
    double condition = 0.0;
};

struct DegeneracyResult {
    bool valid = false;
    uint32_t downsampled_points = 0;
    uint32_t effct_feat_num = 0;
    uint16_t eskf_iterations = 0;
    double res_mean = 0.0;
    InformationSpectrum<6> pose;
    InformationSpectrum<3> trans, rot;
    double min_eig_trans_ratio = 0.0;
    bool degenerate_trans = false;
    bool degenerate_rot = false;
    std::array<double, 21> hth_upper{};
};

inline PoseInformation computePoseInformationMatrix(const Eigen::MatrixXd &h_x)
{
    const auto pose = h_x.leftCols<6>();
    return pose.transpose() * pose;
}

template <int N>
bool evaluateSpectrum(const Eigen::Matrix<double, N, N> &information,
                      InformationSpectrum<N> &spectrum)
{
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, N, N>> solver(information);
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) return false;
    spectrum.values = solver.eigenvalues().cwiseMax(0.0);
    spectrum.weakest = solver.eigenvectors().col(0);
    // Fix the sign for repeatable output. Nearly repeated eigenvalues still have no unique axis.
    Eigen::Index pivot;
    spectrum.weakest.cwiseAbs().maxCoeff(&pivot);
    if (spectrum.weakest(pivot) < 0.0) spectrum.weakest = -spectrum.weakest;
    const double smallest = spectrum.values(0), largest = spectrum.values(N - 1);
    constexpr double condition_cap = 1e9;
    spectrum.condition = smallest > largest / condition_cap ? largest / smallest : condition_cap;
    return true;
}

inline DegeneracyResult evaluateDegeneracyFromInformation(const PoseInformation &information,
                                                         uint32_t effct_feat_num,
                                                         const DegeneracyConfig &config)
{
    DegeneracyResult result;
    if (!effct_feat_num || !information.allFinite()) return result;

    const Eigen::Matrix3d trans = information.topLeftCorner<3, 3>();
    const Eigen::Matrix3d rot = information.bottomRightCorner<3, 3>();
    if (!evaluateSpectrum(information, result.pose) ||
        !evaluateSpectrum(trans, result.trans) || !evaluateSpectrum(rot, result.rot))
        return DegeneracyResult{};

    result.valid = true;
    result.effct_feat_num = effct_feat_num;
    result.min_eig_trans_ratio = result.trans.values(0) / effct_feat_num;
    result.degenerate_trans = result.trans.values(0) < config.eig_threshold_trans;
    result.degenerate_rot = result.rot.values(0) < config.eig_threshold_rot;
    size_t index = 0;
    for (int row = 0; row < 6; ++row)
        for (int col = row; col < 6; ++col)
            result.hth_upper[index++] = information(row, col);
    return result;
}

class ScanDegeneracyTracker {
public:
    void beginScan(uint32_t downsampled_points)
    {
        downsampled_points_ = downsampled_points;
        effective_points_ = 0;
        iterations_ = 0;
        residual_ = 0.0;
    }

    void recordInvalidIteration() { ++iterations_; }

    void recordIteration(const Eigen::MatrixXd &h_x, uint32_t effective_points, double residual)
    {
        ++iterations_;
        information_ = computePoseInformationMatrix(h_x);
        effective_points_ = effective_points;
        residual_ = residual;
    }

    DegeneracyResult finishScan(const DegeneracyConfig &config) const
    {
        auto result = evaluateDegeneracyFromInformation(information_, effective_points_, config);
        result.downsampled_points = downsampled_points_;
        result.eskf_iterations = iterations_;
        result.res_mean = residual_;
        return result;
    }

private:
    PoseInformation information_ = PoseInformation::Zero();
    uint32_t downsampled_points_ = 0, effective_points_ = 0;
    uint16_t iterations_ = 0;
    double residual_ = 0.0;
};

}  // namespace fast_lio
