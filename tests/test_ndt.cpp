// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <open3d/geometry/PointCloud.h>
#include <open3d/geometry/TriangleMesh.h>
#include <open3d/visualization/utility/DrawGeometry.h>
// #include <smooth/calib/calibrator.hpp>
#include <smooth/calib/residuals/ndt_residual.hpp>
#include <smooth/calib/sensors/lidar.hpp>
// #include <smooth/calib/solver/solver.hpp>
#include <smooth/calib/algebra/exprs/var.hpp>
#include <smooth/calib/algebra/trajs/constant.hpp>
#include <smooth/calib/algebra/trajs/spline_impl.hpp>
#include <smooth/calib/algebra/traversal.hpp>
#include <smooth/calib/types.hpp>
#include <smooth/se3.hpp>
#include <smooth/spline/bspline.hpp>
#include <spdlog/spdlog.h>

using namespace smooth;
using namespace smooth::calib;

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
    pp1.push_back(pp1.back() + (Vec6d::UnitX() + 0.2 * Vec6d::Random()));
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
    auto box_pts    = box->SamplePointsUniformly(N_sample, false, seed);
    box_pts->Transform(spline_exact(t).inverse().matrix());
    for (const auto & p_ik : box_pts->points_) { pcl.push_back(NdtResidual::StampedPoint{.t_S = t, .p_S = p_ik}); }
  }

  std::vector<std::shared_ptr<const Expr<SE3d>>> spline_expr(spline_exact.ctrl_pts().size());

  for (auto i = 0u; i < spline_exact.ctrl_pts().size(); ++i) {
    auto var       = Var<SE3d>::Create(SE3d::Random(), Vec6d::Ones());
    spline_expr[i] = std::dynamic_pointer_cast<const Expr<SE3d>>(var);
  }

  auto lidar = std::make_shared<Lidar>(
    "lidar",
    ConstantTraj<double>::CreateFromVal(0),
    SplineTraj<SE3d, 3>::CreateFromExpr(spline_exact.t_min(), spline_exact.dt(), spline_expr));

  auto ndt_residual = std::make_shared<NdtResidual>(
    lidar,
    pcl,
    NdtResidual::Settings{
      .num_nns       = 20,
      .pt_separation = 10,
    });

  ValueMap ys;
  // set trajectory to exact trajectory
  for (auto i = 0u; i < spline_exact.ctrl_pts().size(); ++i) {
    ys.insert({spline_expr[i].get(), spline_exact.ctrl_pts()[i]});
  }
  const auto ideal_val = evaluate(*ndt_residual, ys);

  // visualize
  auto residual_geom = ndt_residual->get_geometry();
  ndt_residual->update_geometry(ys);
  // open3d::visualization::DrawGeometries({residual_geom});

  // set trajectory to noisy trajectory
  for (auto i = 0u; i < spline_noise.ctrl_pts().size(); ++i) { ys[spline_expr[i].get()] = spline_noise.ctrl_pts()[i]; }
  const auto pre_solve_val = evaluate(*ndt_residual, ys);

  spdlog::info("Ideal val: {}", ideal_val.cwiseAbs().sum());
  spdlog::info("Pre solve val: {}", pre_solve_val.cwiseAbs().sum());

  // TODO: solve
  //
  // auto x = cal.get_x0();
  // const SolveOptions opts{.verbose = true};
  // solve(cal, wrt(x), opts);
  //
  // const double post_solve_val = ndt_residual->operator()(cal.vm()).norm();
  //
  // // ndt_residual->update_geometry(cal.vm());
  // // open3d::visualization::DrawGeometries({residual_geom});
  //
  // spdlog::info("Ideal: {}", ideal_val);
  // spdlog::info("Pre-S: {}", pre_solve_val);
  // spdlog::info("Pos-S: {}", post_solve_val);
  //
  // ASSERT_LE(post_solve_val, ideal_val * 1.1);
  // ASSERT_LE(post_solve_val, 2.5e-3);
  // ASSERT_GE(pre_solve_val, 1e-2);
}
