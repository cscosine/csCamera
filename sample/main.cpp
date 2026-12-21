// Points in front of a camera to its image and back: the pinhole model, with the distortion of a lens, and the Mei
// model of a wide angle one. It ends with 0 when every result is the expected one.

#include <csCamera/CameraDistortionModel_impl.hpp>
#include <csCamera/Camera_impl.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <iostream>

namespace {

constexpr auto kTolerance = 1e-6;

bool check(const char *what, bool passed) {
  std::cout << what << (passed ? ": passed" : ": FAILED") << '\n';
  return passed;
}

} // namespace

int main() {
  const csCamera::Camerad camera(500.0, 500.0, 320.0, 240.0, 640, 480);
  std::cout << camera.toString() << '\n';

  // a point for each column: the first on the axis of the camera
  Eigen::Matrix3Xd points(3, 3);
  points << 0.0, 0.5, -0.4, //
      0.0, 0.25, 0.3,       //
      2.0, 2.0, 4.0;
  const Eigen::Matrix2Xd directions = points.colwise().hnormalized();

  const Eigen::Matrix2Xd image = camera.points3D_to_image(points);
  std::cout << "image:\n" << image << '\n';
  bool passed = check("projection", (image.col(0) - camera.center()).norm() < kTolerance &&
                                        (image.col(1) - Eigen::Vector2d(445.0, 302.5)).norm() < kTolerance);
  passed = check("unprojection", (camera.pointsImage_to_Z1(image) - directions).norm() < kTolerance) && passed;

  // the lens: k1, k2, k3, p1, p2
  const csCamera::CameraDistortionModeld lens(-0.2, 0.05, 0.0, 0.001, -0.001);
  const Eigen::Matrix2Xd distorted = lens.distort(directions);
  std::cout << "with the lens:\n" << camera.pointsZ1_to_image(distorted) << '\n';
  passed = check("distortion",
                 (distorted - directions).norm() > 1e-3 && (lens.undistort(distorted) - directions).norm() < 1e-4) &&
           passed;

  // the Mei model with epsilon 0 is the pinhole one
  const csCamera::CameraMeid pinhole(500.0, 500.0, 320.0, 240.0, 640, 480, 0.0);
  const csCamera::CameraMeid wide(500.0, 500.0, 320.0, 240.0, 640, 480, 0.8);
  Eigen::Matrix2Xd same(2, points.cols());
  Eigen::Matrix2Xd closer(2, points.cols());
  pinhole.points3D_to_image(points, same);
  wide.points3D_to_image(points, closer);
  passed = check("Mei model", (same - image).norm() < kTolerance &&
                                  (closer.col(1) - camera.center()).norm() < (image.col(1) - camera.center()).norm()) &&
           passed;

  std::cout << (passed ? "csCamera: passed" : "csCamera: FAILED") << '\n';
  return passed ? 0 : 1;
}
