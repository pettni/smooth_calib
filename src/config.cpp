// Copyright (C) 2023 Petter Nilsson. MIT License.

#include "smooth/calib/config.hpp"

#include <ezconfig/yaml.hpp>
#include <ezconfig/yaml_types/stl.hpp>
#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/algebra/exprs/expr_base.hpp"

namespace smooth::calib {

CalibrationProblemData read_problem(const YAML::Node & cfg)
{
  const auto & expr_cfg         = cfg["expr"];
  const auto & traj_cfg         = cfg["traj"];
  const auto & sensor_cfg       = cfg["sensors"];
  const auto & data_cfg         = cfg["data"];
  const auto & data_sources_cfg = data_cfg["sources"];
  const auto & data_trans_cfg   = data_cfg["transforms"];
  const auto & residuals_cfg    = cfg["residuals"];

  spdlog::info("EXPRESSIONS");
  std::unordered_map<std::string, std::shared_ptr<ExprBase>> exprs;
  for (const auto & yaml : expr_cfg) {
    const auto & name = yaml.first.as<std::string>();
    auto new_expr     = ExprBase::Create(yaml.second, ExprBase::FactoryArg{.exprs = exprs});
    if (exprs.contains(name)) { throw std::runtime_error(fmt::format("Duplicate expression name '{}'", name)); }
    exprs[name] = std::move(new_expr);
  }

  for (const auto & [name, expr] : exprs) {
    spdlog::info("  {:<20}   dof={:<2}   name={:<20}", name, expr->name(), expr->dof());
  }

  spdlog::info("TRAJECTORIES");
  std::unordered_map<std::string, std::shared_ptr<TrajBase>> trajs;
  for (const auto & yaml : traj_cfg) {
    auto new_traj = TrajBase::Create(yaml, TrajBase::FactoryArg{.exprs = exprs, .trajs = trajs});
    if (trajs.contains(new_traj->name())) {
      throw std::runtime_error(fmt::format("Duplicate trajectory name '{}'", new_traj->name()));
    }
    trajs[new_traj->name()] = std::move(new_traj);
  }

  for (const auto & [name, traj] : trajs) { spdlog::info("  {:<20}   dof={:<2}", name, traj->dof()); }

  spdlog::info("CREATING SENSORS");
  std::unordered_map<std::string, std::shared_ptr<Sensor>> sensors;
  for (const auto & yaml : sensor_cfg) {
    auto new_sensor = Sensor::Create(yaml, Sensor::FactoryArg{.exprs = exprs, .trajs = trajs});
    if (sensors.contains(new_sensor->name_)) {
      throw std::runtime_error(fmt::format("Duplicate sensor name '{}'", new_sensor->name_));
    }
    sensors[new_sensor->name_] = std::move(new_sensor);
  }

  for (const auto & [name, sensor] : sensors) { spdlog::info("  {:<20}   name={:<20}", name, sensor->name_); }

  spdlog::info("READING DATASETS");
  const auto data_sources = data_sources_cfg.as<std::vector<std::shared_ptr<DataSource>>>();
  std::unordered_map<std::string, Dataset> datasets{};
  for (const auto & data_source : data_sources) {
    for (auto & [name, dataset] : data_source->read()) {
      if (datasets.contains(name)) { throw std::runtime_error(fmt::format("Duplicate dataset name {}", name)); }
      datasets[name] = std::move(dataset);
      spdlog::info(
        "  {:<20}   type={:<2}   size={:>10}",
        name,
        datasets.at(name).index(),
        std::visit([](const auto & x) { return x.size(); }, datasets.at(name)));
    }
  }

  spdlog::info("TRANSFORMING DATASETS");
  for (auto i = 0u; const auto & yaml : data_trans_cfg) {
    const auto input     = yaml["input"].as<std::string>();
    const auto output    = yaml["output"].as<std::string>();
    const auto transform = yaml["transform"].as<std::unique_ptr<Transform>>();
    spdlog::info("  Applying transform {}: {}->{}", i++, input, output);
    datasets[output] = transform->apply(datasets.at(input));
  }

  // find minimal time among samples
  std::chrono::nanoseconds t0{std::numeric_limits<std::chrono::nanoseconds::rep>::max()};
  for (const auto & [name, dataset] : datasets) {
    std::visit(
      [&t0](const auto & x) {
        for (const auto & sample : x) { t0 = std::min(t0, sample.t_S); }
      },
      dataset);
  }

  spdlog::info("CREATING RESIDUALS WITH T0={}ns", t0.count());
  Residual::FactoryArg rfa{
    .t_ref   = t0,
    .exprs   = exprs,
    .sensors = sensors,
    .data    = datasets,
  };

  std::vector<std::shared_ptr<Residual>> residuals;
  for (const auto & yaml : residuals_cfg) {
    auto new_residuals = Residual::Create(yaml, rfa);
    spdlog::info("  created {} new residuals", new_residuals.size());
    std::move(new_residuals.begin(), new_residuals.end(), std::back_inserter(residuals));
  }

  return {
    .exprs     = std::move(exprs),
    .trajs     = std::move(trajs),
    .sensors   = std::move(sensors),
    .datasets  = std::move(datasets),
    .residuals = std::move(residuals),
  };
}

}  // namespace smooth::calib
