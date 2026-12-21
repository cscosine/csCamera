#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>

#include <csCamera/CameraDistortionModel_impl.hpp>

TEST_CASE("CameraDistortionModel", "[CameraDistortionModel]") {

  csCamera::CameraDistortionModeld cdm(-0.323809, 0.006031, 0.099565, 0.000000, 0.000000, 0.000000, -0.018420, 0.034603,
                                       -0.133942, 0.004625, 0.050119, -0.011123);

  {
    auto dist = cdm.distort(Eigen::Matrix2Xd::Random(2, 10));
    cdm.distort(Eigen::Matrix2Xd::Random(2, 10), dist);
    cdm.distort(Eigen::Matrix<double, 2, 10>::Random(2, 10), dist);

    Eigen::Matrix2d d_out_d_source_22, d_out_d_p1p2_22;
    Eigen::Matrix<double, 2, 3> d_out_d_k1k2k3_23, d_out_d_k4k5k6_23;
    Eigen::Matrix<double, 2, 4> d_out_d_s1xs2xs3ys4y_24;
    [[maybe_unused]] auto dist2 = cdm.distort_jacobians(Eigen::Vector2d::Random(), d_out_d_source_22, d_out_d_k1k2k3_23,
                                                        d_out_d_k4k5k6_23, d_out_d_p1p2_22, d_out_d_s1xs2xs3ys4y_24);
    [[maybe_unused]] auto dist3 = cdm.distort_jacobians(Eigen::Vector2d::Random(), d_out_d_source_22);

    auto undist = cdm.undistort(dist);

    [[maybe_unused]] auto undist1 = cdm.undistortSinglePoint(Eigen::Vector2d::Random());
  }
  {
    auto dist = cdm.distort(Eigen::Matrix<double, 2, 10>::Random(2, 10));
    cdm.distort(Eigen::Matrix2Xd::Random(2, 10), dist);
    cdm.distort(Eigen::Matrix<double, 2, 10>::Random(2, 10), dist);
  }
  {
    auto dist = cdm.distort(Eigen::Matrix<double, 2, 10>::Random(2, 10));
    cdm.distort(Eigen::Matrix2Xd::Random(2, 10), dist);
    cdm.distort(Eigen::Matrix<double, 2, 10>::Random(2, 10), dist);
  }

  for (int i = 0; i < 1000; i++) {
    Eigen::Vector2d source = Eigen::Vector2d::Random() * 0.01;
    Eigen::Vector2d dist = cdm.distort(source);
    Eigen::Vector2d undist = cdm.undistort(dist, 100);
    REQUIRE((source - undist).squaredNorm() <= 1e-6);
  }
}

TEST_CASE("CameraDistortionModel jacobians match finite differences", "[CameraDistortionModel]") {
  using Params = Eigen::Matrix<double, 12, 1>; // k1 k2 k3 p1 p2 k4 k5 k6 s1x s2x s3y s4y: the constructor's order
  const Params params =
      (Params() << -0.32, 0.06, 0.09, 0.01, -0.02, 0.05, -0.018, 0.034, -0.013, 0.004, 0.05, -0.011).finished();
  const auto model = [](const Params &q) {
    return csCamera::CameraDistortionModeld(q(0), q(1), q(2), q(3), q(4), q(5), q(6), q(7), q(8), q(9), q(10), q(11));
  };
  const csCamera::CameraDistortionModeld cdm = model(params);
  const double h = 1e-6;
  const double tol = 1e-6;

  for (int i = 0; i < 100; i++) {
    const Eigen::Vector2d source = Eigen::Vector2d::Random() * 0.8;

    Eigen::Matrix2d d_out_d_source, d_out_d_p1p2, d_out_d_source_only;
    Eigen::Matrix<double, 2, 3> d_out_d_k1k2k3, d_out_d_k4k5k6;
    Eigen::Matrix<double, 2, 4> d_out_d_s1xs2xs3ys4y;
    const Eigen::Vector2d out = cdm.distort_jacobians(source, d_out_d_source, d_out_d_k1k2k3, d_out_d_k4k5k6,
                                                      d_out_d_p1p2, d_out_d_s1xs2xs3ys4y);
    const Eigen::Vector2d out_only = cdm.distort_jacobians(source, d_out_d_source_only);
    const Eigen::Vector2d expected = cdm.distort(source);
    REQUIRE((out - expected).norm() <= 1e-12);
    REQUIRE((out_only - expected).norm() <= 1e-12);

    Eigen::Matrix2d numeric_d_source;
    for (int c = 0; c < 2; c++) {
      const Eigen::Vector2d step = Eigen::Vector2d::Unit(c) * h;
      const Eigen::Vector2d plus = cdm.distort(Eigen::Vector2d(source + step));
      const Eigen::Vector2d minus = cdm.distort(Eigen::Vector2d(source - step));
      numeric_d_source.col(c) = (plus - minus) / (2 * h);
    }
    REQUIRE((d_out_d_source - numeric_d_source).cwiseAbs().maxCoeff() <= tol);
    REQUIRE((d_out_d_source_only - numeric_d_source).cwiseAbs().maxCoeff() <= tol);

    Eigen::Matrix<double, 2, 12> numeric_d_params;
    for (int c = 0; c < 12; c++) {
      const Params step = Params::Unit(c) * h;
      const Eigen::Vector2d plus = model(params + step).distort(source);
      const Eigen::Vector2d minus = model(params - step).distort(source);
      numeric_d_params.col(c) = (plus - minus) / (2 * h);
    }
    REQUIRE((d_out_d_k1k2k3 - numeric_d_params.middleCols<3>(0)).cwiseAbs().maxCoeff() <= tol);
    REQUIRE((d_out_d_p1p2 - numeric_d_params.middleCols<2>(3)).cwiseAbs().maxCoeff() <= tol);
    REQUIRE((d_out_d_k4k5k6 - numeric_d_params.middleCols<3>(5)).cwiseAbs().maxCoeff() <= tol);
    REQUIRE((d_out_d_s1xs2xs3ys4y - numeric_d_params.middleCols<4>(8)).cwiseAbs().maxCoeff() <= tol);
  }
}
