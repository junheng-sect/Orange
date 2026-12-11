#include <gtest/gtest.h>
#include "degeneracy_evaluator.hpp"

namespace {

using namespace fast_lio;

TEST(DegeneracyEvaluator, OrthogonalPlanesUseOnlyThePoseJacobian)
{
    Eigen::MatrixXd h = Eigen::MatrixXd::Ones(6, 12);
    h.leftCols<6>().setIdentity();
    h.topRightCorner(6, 6) *= 1000.0;
    const auto information = computePoseInformationMatrix(h);
    EXPECT_TRUE(information.isIdentity());

    const auto result = evaluateDegeneracyFromInformation(information, 3, {1.0, 1.0});
    ASSERT_TRUE(result.valid);
    EXPECT_TRUE(result.pose.values.isOnes());
    EXPECT_DOUBLE_EQ(result.min_eig_trans_ratio, 1.0 / 3.0);
    EXPECT_DOUBLE_EQ(result.pose.condition, 1.0);
    EXPECT_FALSE(result.degenerate_trans);
    EXPECT_FALSE(result.degenerate_rot);
}

TEST(DegeneracyEvaluator, CorridorHasOneUnconstrainedTranslation)
{
    PoseInformation information = PoseInformation::Identity();
    information.diagonal().head<3>() << 0, 10, 20;
    const auto result = evaluateDegeneracyFromInformation(information, 30, {1.0, 1.0});
    EXPECT_TRUE(result.trans.values.isApprox(Eigen::Vector3d(0, 10, 20)));
    EXPECT_TRUE(result.trans.weakest.isApprox(Eigen::Vector3d::UnitX()));
    EXPECT_DOUBLE_EQ(result.trans.condition, 1e9);
    EXPECT_TRUE(result.degenerate_trans);
    EXPECT_FALSE(result.degenerate_rot);
}

TEST(DegeneracyEvaluator, SinglePlaneHasTwoUnconstrainedTranslations)
{
    PoseInformation information = PoseInformation::Identity();
    information.diagonal().head<3>() << 0, 0, 20;
    const auto result = evaluateDegeneracyFromInformation(information, 20, {});
    EXPECT_TRUE(result.trans.values.isApprox(Eigen::Vector3d(0, 0, 20)));
    EXPECT_DOUBLE_EQ(result.trans.weakest.z(), 0.0);
}

TEST(DegeneracyEvaluator, CylinderLeavesAxialRotationUnconstrained)
{
    Eigen::MatrixXd h(8, 6);
    int row = 0;
    for (const auto &normal : {Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(0, 1, 0),
                               Eigen::Vector3d(-1, 0, 0), Eigen::Vector3d(0, -1, 0)}) {
        for (double z : {-1.0, 1.0}) {
            const Eigen::Vector3d point = normal + z * Eigen::Vector3d::UnitZ();
            h.row(row++) << normal.transpose(), point.cross(normal).transpose();
        }
    }
    const auto result = evaluateDegeneracyFromInformation(computePoseInformationMatrix(h), 8, {});
    EXPECT_TRUE(result.rot.values.isApprox(Eigen::Vector3d(0, 4, 4)));
    EXPECT_TRUE(result.rot.weakest.isApprox(Eigen::Vector3d::UnitZ()));
}

TEST(DegeneracyEvaluator, PacksUpperTriangleInRowOrder)
{
    PoseInformation h = PoseInformation::Identity();
    h.row(0) << 1, 2, 3, 4, 5, 6;
    const auto information = computePoseInformationMatrix(h);
    const auto result = evaluateDegeneracyFromInformation(information, 6, {});
    const std::array<double, 21> expected{
        1, 2, 3, 4, 5, 6, 5, 6, 8, 10, 12, 10, 12, 15, 18, 17, 20, 24, 26, 30, 37};
    EXPECT_EQ(result.hth_upper, expected);
    PoseInformation restored;
    std::size_t index = 0;
    for (int row = 0; row < 6; ++row)
        for (int col = row; col < 6; ++col)
            restored(row, col) = restored(col, row) = result.hth_upper[index++];
    EXPECT_EQ(restored, information);
}

TEST(DegeneracyEvaluator, UsesLastValidIterationAndClearsBetweenScans)
{
    ScanDegeneracyTracker tracker;
    tracker.beginScan(42);
    tracker.recordInvalidIteration();
    tracker.recordIteration(Eigen::MatrixXd::Identity(6, 6), 6, 0.1);
    tracker.recordIteration(2 * Eigen::MatrixXd::Identity(6, 6), 6, 0.2);
    tracker.recordInvalidIteration();
    const auto result = tracker.finishScan({});
    ASSERT_TRUE(result.valid);
    EXPECT_EQ(result.downsampled_points, 42u);
    EXPECT_EQ(result.effct_feat_num, 6u);
    EXPECT_EQ(result.eskf_iterations, 4u);
    EXPECT_DOUBLE_EQ(result.res_mean, 0.2);
    EXPECT_DOUBLE_EQ(result.pose.values(0), 4.0);

    tracker.beginScan(1);
    tracker.recordInvalidIteration();
    const auto empty = tracker.finishScan({});
    EXPECT_FALSE(empty.valid);
    EXPECT_FALSE(empty.degenerate_trans);
    EXPECT_EQ(empty.downsampled_points, 1u);
    EXPECT_EQ(empty.effct_feat_num, 0u);
    EXPECT_EQ(empty.eskf_iterations, 1u);
    EXPECT_DOUBLE_EQ(empty.res_mean, 0.0);
}

}  // namespace

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
