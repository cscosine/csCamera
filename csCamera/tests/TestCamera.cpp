#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>

#include <csCamera/CameraDistortionModel_impl.hpp>
#include <csCamera/Camera_impl.hpp>

TEST_CASE("Camera", "[Camera]") {

  csCamera::Camerad cam(100, 100, 50, 50, 100, 100);
  csCamera::CameraMeid camMei(100, 100, 50, 50, 100, 100, 1.0);

  auto im = cam.pointsZ1_to_image(Eigen::Matrix2Xd::Random(2, 100));
  cam.pointsZ1_to_image(Eigen::Matrix2Xd::Random(2, 100), im);

  Eigen::Matrix<double, 2, 4> d_out_d_cam;
  Eigen::Matrix<double, 2, 2> d_out_d_in;

  auto i1 = cam.pointsZ1_to_image_jacobian(Eigen::Vector2d::Random(), d_out_d_in);
  i1 = cam.pointsZ1_to_image_jacobian(Eigen::Vector2d::Random(), d_out_d_cam, d_out_d_in);

  auto pz1 = cam.pointsImage_to_Z1(Eigen::Matrix2Xd::Random(2, 100));

  csCamera::CameraDistortionModeld cdm(-0.323809, 0.006031, 0.099565, 0.000000, 0.000000, 0.000000, -0.018420, 0.034603,
                                       -0.133942, 0.004625, 0.050119, -0.011123);

  auto pi = cam.points3D_to_image(Eigen::Matrix3Xd::Random(3, 100));
  pi = cam.points3D_to_image(Eigen::Matrix3Xd::Random(3, 100), cdm);

  REQUIRE(cam.epsilon() == 0.0); // pinhole: the unified model with xi = 0
  REQUIRE(camMei.epsilon() == 1.0);

  csCamera::Camerad &camRef = camMei;
  pi = camRef.points3D_to_image(Eigen::Matrix3Xd::Random(3, 100));
  pi = camRef.points3D_to_image(Eigen::Matrix3Xd::Random(3, 100), cdm);
}

TEST_CASE("Camera jacobians match finite differences", "[Camera]") {
  using Params = Eigen::Vector4d; // fx fy cx cy: the order of d_out_d_cam
  const Params params(420, 380, 320, 240);
  const auto camera = [](const Params &q) { return csCamera::Camerad(q(0), q(1), q(2), q(3), 640, 480); };
  const csCamera::Camerad cam = camera(params);
  const double h = 1e-6;
  const double tol = 1e-5;

  for (int i = 0; i < 100; i++) {
    const Eigen::Vector2d source = Eigen::Vector2d::Random();

    Eigen::Matrix<double, 2, 4> d_out_d_cam, numeric_d_out_d_cam;
    Eigen::Matrix2d d_out_d_in, d_out_only_d_in, numeric_d_out_d_in;
    const Eigen::Vector2d out = cam.pointsZ1_to_image_jacobian(source, d_out_d_cam, d_out_d_in);
    const Eigen::Vector2d out_only = cam.pointsZ1_to_image_jacobian(source, d_out_only_d_in);
    REQUIRE((out - cam.pointsZ1_to_image(source)).norm() <= 1e-9);
    REQUIRE((out_only - out).norm() <= 1e-9);

    for (int c = 0; c < 2; c++) {
      const Eigen::Vector2d step = Eigen::Vector2d::Unit(c) * h;
      numeric_d_out_d_in.col(c) = (cam.pointsZ1_to_image(Eigen::Vector2d(source + step)) -
                                   cam.pointsZ1_to_image(Eigen::Vector2d(source - step))) /
                                  (2 * h);
    }
    for (int c = 0; c < 4; c++) {
      const Params step = Params::Unit(c) * h;
      numeric_d_out_d_cam.col(c) =
          (camera(params + step).pointsZ1_to_image(source) - camera(params - step).pointsZ1_to_image(source)) / (2 * h);
    }
    REQUIRE((d_out_d_in - numeric_d_out_d_in).cwiseAbs().maxCoeff() <= tol);
    REQUIRE((d_out_only_d_in - numeric_d_out_d_in).cwiseAbs().maxCoeff() <= tol);
    REQUIRE((d_out_d_cam - numeric_d_out_d_cam).cwiseAbs().maxCoeff() <= tol);
  }

  // float: the jacobian of the source only returns the camera's scalar type
  const csCamera::Cameraf camf(420, 380, 320, 240, 640, 480);
  Eigen::Matrix2f d_outf_d_in;
  const Eigen::Vector2f outf = camf.pointsZ1_to_image_jacobian(Eigen::Vector2f(0.1f, -0.2f), d_outf_d_in);
  REQUIRE(std::abs(outf.x() - 362.0f) <= 1e-3f);
}
