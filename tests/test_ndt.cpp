// Copyright (C) 2022 Petter Nilsson. MIT License.

#define SMOOTH_HAS_FMT

#include <fstream>

#include <gtest/gtest.h>
#include <open3d/geometry/PointCloud.h>
#include <open3d/geometry/TriangleMesh.h>
#include <open3d/visualization/utility/DrawGeometry.h>
#if __has_include(<open3d/utility/Random.h>)
#include <open3d/utility/Random.h>
#endif
#include <smooth/calib/algebra/exprs/var.hpp>
#include <smooth/calib/algebra/trajs/constant.hpp>
#include <smooth/calib/algebra/trajs/spline_impl.hpp>
#include <smooth/calib/algebra/traversal.hpp>
#include <smooth/calib/problem.hpp>
#include <smooth/calib/residuals/ndt_residual.hpp>
#include <smooth/calib/sensors/lidar.hpp>
#include <smooth/calib/types.hpp>
#include <smooth/optim.hpp>
#include <smooth/se3.hpp>
#include <smooth/spline/bspline.hpp>
#include <spdlog/spdlog.h>

using namespace smooth;
using namespace smooth::calib;

static constexpr auto kViz   = false;
static constexpr auto kGraph = false;

TEST(Ndt, DofCountsSampledPoints)
{
  const auto lidar = std::make_shared<Lidar>(
    "lidar", ConstantTraj<double>::CreateFromVal(0.), ConstantTraj<SE3d>::CreateFromVal(SE3d::Identity()));
  const std::vector<NdtResidual::StampedPoint> points{
    {0., Vec3d::Zero()},
    {1., Vec3d::UnitX()},
    {2., Vec3d::UnitY()},
    {3., Vec3d::UnitZ()},
    {4., Vec3d::Ones()},
    {5., -Vec3d::Ones()},
  };

  EXPECT_EQ(NdtResidual(lidar, points, NdtResidual::Settings{.pt_separation = 2}).dof(), 3);
  EXPECT_EQ(NdtResidual(lidar, points, NdtResidual::Settings{.pt_separation = 4}).dof(), 2);
}

TEST(Ndt, BipartiteSignedPlaneDistance)
{
  const auto pose  = Var<SE3d>::Create(SE3d::Identity());
  const auto lidar = std::make_shared<Lidar>(
    "lidar", ConstantTraj<double>::CreateFromVal(0.), ConstantTraj<SE3d>::CreateFromExpr(pose));
  const std::vector<NdtResidual::StampedPoint> points{
    {0., {0.25, -0.5, 1.5}},
    {1., {-0.5, 0.25, 2.25}},
  };
  const std::vector<Vec3d> plane{{-1., -1., 2.}, {-1., 1., 2.}, {1., -1., 2.}, {1., 1., 2.}};
  const auto residual = std::make_shared<NdtResidual>(
    lidar, points, plane, NdtResidual::Settings{.num_nns = 4, .pt_separation = 1, .bipartite = true});
  Problem prob(std::vector<std::shared_ptr<Residual>>{residual});

  const auto x0 = prob.x0();
  Vec6d dz      = Vec6d::Zero();
  dz(2)         = 0.75;
  const auto x  = smooth::rplus(x0, dz);
  EXPECT_TRUE(prob(x0).isApprox(Vec2d{-0.5, 0.25}));
  EXPECT_TRUE(prob(x).isApprox(Vec2d{0.25, 1.}));

  const Eigen::MatrixXd J = prob.jacobian(x);
  EXPECT_TRUE(J.col(2).isApprox(Vec2d::Ones()));
  const auto [value, J_num] = smooth::diff::dr<1, smooth::diff::Type::Numerical>(prob, smooth::wrt(x));
  EXPECT_TRUE(J.isApprox(J_num, 1e-6));
}

TEST(Ndt, BipartiteRequiresPlaneSupport)
{
  const auto lidar = std::make_shared<Lidar>(
    "lidar", ConstantTraj<double>::CreateFromVal(0.), ConstantTraj<SE3d>::CreateFromVal(SE3d::Identity()));
  const std::vector<NdtResidual::StampedPoint> points{{0., Vec3d::UnitZ()}, {1., Vec3d::UnitY()}};
  const std::vector<Vec3d> line{Vec3d::Zero(), Vec3d::UnitX(), -Vec3d::UnitX()};
  NdtResidual::Settings settings{.num_nns = 3, .bipartite = true};
  EXPECT_THROW(NdtResidual(lidar, points, settings), std::invalid_argument);

  const NdtResidual residual(lidar, points, line, settings);
  EXPECT_TRUE(evaluate(residual).isZero());

  settings.num_nns = 2;
  EXPECT_THROW(NdtResidual(lidar, points, line, settings), std::invalid_argument);
  settings.num_nns               = 3;
  settings.use_second_eigenvalue = true;
  EXPECT_THROW(NdtResidual(lidar, points, line, settings), std::invalid_argument);
}

TEST(Ndt, Cube)
{
  std::srand(5);

  const double dt_spline = 1.;
  const double dt_sample = 0.01;
  const int N_sample     = 12;  // one point per triangle
  const double R         = 4.;

  // generate random motion
  std::vector<smooth::SE3d> pp1{smooth::SE3d::Identity()}, pp2{smooth::SE3d::Identity()};
  for (auto i = 0u; i < 8; ++i) {
    pp1.push_back(pp1.back() + (Vec6d::UnitX() + 0.3 * Vec6d::Random()));
    pp2.push_back(pp2.back() + Vec6d::UnitX());
  }
  smooth::BSpline<3, smooth::SE3d> spline_noise(0, dt_spline, pp1);
  smooth::BSpline<3, smooth::SE3d> spline_exact(0, dt_spline, pp2);

  // generate box
  auto box = open3d::geometry::TriangleMesh::CreateBox(2 * R, 2 * R, 2 * R);
  box->Translate(-Vec3d::Constant(R));

  // sample box along trajectory
  std::vector<NdtResidual::StampedPoint> pcl;
  for (double t = spline_exact.t_min(); t < spline_exact.t_max(); t += dt_sample) {
    const auto seed = std::rand();
#if __has_include(<open3d/utility/Random.h>)
    open3d::utility::random::Seed(seed);
    auto box_pts = box->SamplePointsUniformly(N_sample);
#else
    auto box_pts = box->SamplePointsUniformly(N_sample, false, seed);
#endif
    box_pts->Transform(spline_exact(t).inverse().matrix());
    for (const auto & p_ik : box_pts->points_) { pcl.push_back(NdtResidual::StampedPoint{.t_S = t, .p_S = p_ik}); }
  }

  std::vector<std::shared_ptr<const Expr<SE3d>>> spline_expr(spline_exact.ctrl_pts().size());

  for (auto i = 0u; i < spline_exact.ctrl_pts().size(); ++i) {
    auto var = Var<SE3d>::Create(spline_noise.ctrl_pts()[i], Vec6d::Ones());  // prior is noisy value
    var->set_name(fmt::format("knot_{}", i));
    spline_expr[i] = std::dynamic_pointer_cast<const Expr<SE3d>>(var);
  }

  auto lidar_traj = SplineTraj<SE3d, 3>::CreateFromExpr(spline_exact.t_min(), spline_exact.dt(), spline_expr);
  lidar_traj->set_name("traj");

  auto lidar = std::make_shared<Lidar>("lidar", ConstantTraj<double>::CreateFromVal(0), lidar_traj);

  auto ndt_residual = std::make_shared<NdtResidual>(
    lidar,
    pcl,
    NdtResidual::Settings{
      .num_nns       = 20,
      .pt_separation = 10,
    });
  ndt_residual->set_name("ndt");

  // set to exact value
  ValueMap ys;
  for (auto i = 0u; i < spline_exact.ctrl_pts().size(); ++i) {
    ys.emplace(spline_expr[i].get(), spline_exact.ctrl_pts()[i]);
  }
  const auto ideal_val = evaluate(*ndt_residual, ys);

  // set trajectory to noisy trajectory
  for (auto i = 0u; i < spline_noise.ctrl_pts().size(); ++i) {
    ys.at(spline_expr[i].get()).get<SE3d>() = spline_noise.ctrl_pts()[i];
  }

  Problem prob(std::vector<std::shared_ptr<const Residual>>{std::dynamic_pointer_cast<Residual>(ndt_residual)});
  auto x = prob.x0();

  auto residual_geom = ndt_residual->get_geometry();

  auto ys_presolve         = prob.value_map(x);
  const auto pre_solve_val = evaluate(*ndt_residual, ys_presolve);

  if (kViz) {
    ndt_residual->update_geometry(ys_presolve);
    open3d::visualization::DrawGeometries({residual_geom});
  }

  const MinimizeOptions opts{.verbose = true};
  minimize<diff::Type::Analytic>(prob, wrt(x), opts);

  auto ys_postsolve         = prob.value_map(x);
  const auto post_solve_val = evaluate(*ndt_residual, ys_postsolve);

  if (kViz) {
    ndt_residual->update_geometry(ys_postsolve);
    open3d::visualization::DrawGeometries({residual_geom});
  }

  if (kGraph) {
    auto graph =
      render_graph(std::ranges::single_view(dynamic_cast<const ExprBase *>(ndt_residual.get())), ys_postsolve);
    std::ofstream myfile("graph.dot");
    myfile << graph;
    myfile.close();
  }

  spdlog::info("Ideal: {}", ideal_val.norm());
  spdlog::info("Pre-S: {}", pre_solve_val.norm());
  spdlog::info("Pos-S: {}", post_solve_val.norm());

  ASSERT_LE(post_solve_val.norm(), ideal_val.norm() * 1.1);

  std::vector<SE3d> fitted_knots;
  for (const auto & knot : spline_expr) { fitted_knots.push_back(ys_postsolve.at(knot.get()).get<SE3d>()); }
  const BSpline<3, SE3d> fitted(spline_exact.t_min(), dt_spline, fitted_knots);

  // Align the first pose because the lidar objective is invariant to a common rigid transform.
  const auto trajectory_rmse = [&](const BSpline<3, SE3d> & estimate) {
    const double t0      = spline_exact.t_min();
    const SE3d alignment = spline_exact(t0) * estimate(t0).inverse();
    Vec2d squared_error  = Vec2d::Zero();
    int count            = 0;
    for (double t = t0; t < spline_exact.t_max(); t += dt_sample) {
      const SE3d error = spline_exact(t).inverse() * alignment * estimate(t);
      squared_error.x() += error.r3().squaredNorm();
      squared_error.y() += error.so3().log().squaredNorm();
      ++count;
    }
    return Vec2d((squared_error / count).cwiseSqrt());
  };

  const auto before = trajectory_rmse(spline_noise);
  const auto after  = trajectory_rmse(fitted);
  spdlog::info("Position RMSE (m): {} -> {}", before.x(), after.x());
  spdlog::info("Rotation RMSE (rad): {} -> {}", before.y(), after.y());
  EXPECT_LT(after.x(), 0.5 * before.x());
  EXPECT_LT(after.y(), 0.5 * before.y());
}
