#include <catch2/catch_template_test_macros.hpp>
#include <catch2/catch_test_macros.hpp>

#include <csCamera/Utils_impl.hpp>

TEMPLATE_TEST_CASE("Utils", "[Utils::points3D_to_z1]", float, double) {
  using T = TestType;

  T epsilon = 1;
  {
    Eigen::Matrix<T, 3, Eigen::Dynamic> source(3, 100);
    source.setRandom();
    {
      auto ret = csCamera::Utils::points3D_to_z1(source);
      REQUIRE(ret.cols() == source.cols());
      REQUIRE(((ret.row(0).array() - source.row(0).array() / source.row(2).array()).array() <
               Eigen::NumTraits<float>::dummy_precision())
                  .all());
    }
    {
      auto ret = csCamera::Utils::unitSpherePoint_to_z1_mei(source, epsilon);
      REQUIRE(ret.cols() == source.cols());
      REQUIRE(((ret.row(0).array() - source.row(0).array() / (source.row(2).array() + epsilon)).array() <
               Eigen::NumTraits<float>::dummy_precision())
                  .all());
    }

    {
      Eigen::Matrix<T, 2, Eigen::Dynamic> ret2(2, source.cols());
      csCamera::Utils::points3D_to_z1(source, ret2);
    }
    {
      Eigen::Matrix<T, 2, Eigen::Dynamic> ret2(2, source.cols());
      csCamera::Utils::unitSpherePoint_to_z1_mei(source, epsilon, ret2);
      REQUIRE(ret2.cols() == source.cols());
    }

    {
      Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> ret3(2, source.cols());
      csCamera::Utils::points3D_to_z1(source, ret3);
      REQUIRE(ret3.cols() == source.cols());
    }
    {
      Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> ret3(2, source.cols());
      csCamera::Utils::unitSpherePoint_to_z1_mei(source, epsilon, ret3);
      REQUIRE(ret3.cols() == source.cols());
    }
  }

  {
    Eigen::Matrix<T, 3, 10> source;
    source.setRandom();
    source.colwise().normalize();
    {
      auto ret = csCamera::Utils::points3D_to_z1(source);
      REQUIRE(ret.cols() == source.cols());
      REQUIRE(((ret.row(0).array() - source.row(0).array() / source.row(2).array()).array() <
               Eigen::NumTraits<float>::dummy_precision())
                  .all());
    }
    {
      auto ret = csCamera::Utils::unitSpherePoint_to_z1_mei(source, epsilon);
      auto ret2 = csCamera::Utils::pointsZ1_to_unitSpherePoint_mei(ret, epsilon);
      REQUIRE(ret.cols() == source.cols());
      REQUIRE(((ret.row(0).array() - source.row(0).array() / (source.row(2).array() + epsilon)).array() <
               Eigen::NumTraits<float>::dummy_precision())
                  .all());
    }

    Eigen::Matrix<T, 2, 10> ret2(2, source.cols());
    {
      csCamera::Utils::points3D_to_z1(source, ret2);
      REQUIRE(ret2.cols() == source.cols());
    }
    {
      csCamera::Utils::unitSpherePoint_to_z1_mei(source, epsilon, ret2);
      Eigen::Matrix<T, 3, 10> retus;
      csCamera::Utils::pointsZ1_to_unitSpherePoint_mei(ret2, epsilon, retus);
      REQUIRE(ret2.cols() == source.cols());
    }

    Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> ret3(2, source.cols());
    {
      csCamera::Utils::points3D_to_z1(source, ret3);
      REQUIRE(ret3.cols() == source.cols());
    }
    {
      csCamera::Utils::unitSpherePoint_to_z1_mei(source, epsilon, ret3);
      REQUIRE(ret3.cols() == source.cols());
    }
  }

  {
    Eigen::Matrix<T, 3, 1> source;
    source.setRandom();
    {
      Eigen::Matrix<T, 2, 3> d_out_d_in;
      auto ret = csCamera::Utils::points3D_to_z1_jacob(source, d_out_d_in);
    }
    // test mei
    {
      bool ok;
      auto ret = csCamera::Utils::unitSpherePoint_to_z1_mei(source, epsilon, ok);
    }
    {
      Eigen::Matrix<T, 2, 3> d_out_d_in;
      Eigen::Matrix<T, 2, 1> d_out_d_epsilon;
      auto ret = csCamera::Utils::unitSpherePoint_to_z1_mei_jacob(source, epsilon, d_out_d_in, d_out_d_epsilon);
    }
    {
      Eigen::Matrix<T, 2, 3> d_out_d_in;
      auto ret = csCamera::Utils::unitSpherePoint_to_z1_mei_jacob(source, epsilon, d_out_d_in);
    }
  }

  // multiple jacobians
  {
    Eigen::Matrix<T, 3, Eigen::Dynamic> source(3, 100);
    source.setRandom();
    Eigen::Matrix<T, 2, Eigen::Dynamic> d_out_d_in(2, 3 * source.cols());
    for (int i = 0; i < source.cols(); i++) {
      auto block = d_out_d_in.middleCols(i * 3, 3);
      auto ret = csCamera::Utils::points3D_to_z1_jacob(source.col(i), block);
      REQUIRE(d_out_d_in(0, 3 * i) == 1 / source.col(i).z());
    }
  }
}

TEST_CASE("Utils jacobians match finite differences", "[Utils]") {
  const double h = 1e-6;
  const double tol = 1e-6;
  const double epsilon = 0.8;

  for (int i = 0; i < 100; i++) {
    Eigen::Vector3d in = Eigen::Vector3d::Random();
    in.z() = 1.0 + std::abs(in.z()); // in front of the camera, away from z = 0

    Eigen::Matrix<double, 2, 3> d_z1_d_in, numeric_d_z1_d_in;
    Eigen::Matrix<double, 2, 3> d_mei_d_in, d_mei_only_d_in, numeric_d_mei_d_in;
    Eigen::Vector2d d_mei_d_epsilon;
    csCamera::Utils::points3D_to_z1_jacob(in, d_z1_d_in);
    csCamera::Utils::unitSpherePoint_to_z1_mei_jacob(in, epsilon, d_mei_d_in, d_mei_d_epsilon);
    csCamera::Utils::unitSpherePoint_to_z1_mei_jacob(in, epsilon, d_mei_only_d_in);

    const auto z1 = [](const Eigen::Vector3d &p) { return Eigen::Vector2d(csCamera::Utils::points3D_to_z1(p)); };
    const auto mei = [](const Eigen::Vector3d &p, double e) {
      return Eigen::Vector2d(csCamera::Utils::unitSpherePoint_to_z1_mei(p, e));
    };
    for (int c = 0; c < 3; c++) {
      const Eigen::Vector3d step = Eigen::Vector3d::Unit(c) * h;
      numeric_d_z1_d_in.col(c) = (z1(in + step) - z1(in - step)) / (2 * h);
      numeric_d_mei_d_in.col(c) = (mei(in + step, epsilon) - mei(in - step, epsilon)) / (2 * h);
    }
    const Eigen::Vector2d numeric_d_mei_d_epsilon = (mei(in, epsilon + h) - mei(in, epsilon - h)) / (2 * h);

    REQUIRE((d_z1_d_in - numeric_d_z1_d_in).cwiseAbs().maxCoeff() <= tol);
    REQUIRE((d_mei_d_in - numeric_d_mei_d_in).cwiseAbs().maxCoeff() <= tol);
    REQUIRE((d_mei_only_d_in - numeric_d_mei_d_in).cwiseAbs().maxCoeff() <= tol);
    REQUIRE((d_mei_d_epsilon - numeric_d_mei_d_epsilon).cwiseAbs().maxCoeff() <= tol);
  }
}
