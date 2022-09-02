#pragma once

#include <functional>
#include <memory>
#include <ranges>

#include <fmt/format.h>
#include <yaml-cpp/yaml.h>

namespace smooth::calib {

/**
 * @brief A YamlIndustrialPark is a collection of Yaml factories.
 *
 * Inherit from this class to make a type parseble from YAML with tag dispatch.
 *
 * Example:
 * @code
 * struct MyBase : public YamlIndustrialPark<MyBase>
 * {
 *   ...
 * };
 *
 * struct MyDerived1 : public MyBase {};
 *
 * struct MyDerived2 : public MyBase {};
 *
 * # Add factories
 * MyClass::add_cast_factory<MyDerived1>("tag1");
 * MyClass::add_cast_factory<MyDerived2>("tag2");
 * @endcode
 * A yaml string
 * > !tag1
 * > <data that parses to MyDerived1>
 * can now be parsed into std::shared_ptr<MyBase> or std::unique_ptr<MyBase>:
 * @code
 * std::string s = "!tag1 <data>";
 * auto obj = yaml.as<std::shared_ptr<MyBase>>();
 * @endcode
 */
template<typename Base>
class YamlIndustrialPark
{
public:
  /**
   * @brief Add an implicit factory to the park.
   *
   * @param tag factory yaml tag
   *
   * Requires that yaml is directly convertible to Derived, i.e.
   * > yaml.as<Derived>();
   * must be valid. If this is not the case, use add_factory().
   */
  template<typename Derived>
    requires std::is_base_of_v<Base, Derived>
  static void add_cast_factory(const std::string & tag)
  {
    if (tag.size() < 2 || tag[0] != '!') {
      throw std::invalid_argument("Tag must start with '!' and have at least one additional character");
    }
    if (s_factories.contains(tag)) { throw std::invalid_argument(fmt::format("Duplicate factory tag {} added", tag)); }
    s_factories[tag] = [](const YAML::Node & yaml) -> std::unique_ptr<Base> {
      return std::make_unique<Derived>(yaml.as<Derived>());
    };
  }

  /**
   * @brief Add an explicit factory to the park.
   *
   * @param tag factory yaml tag
   * @param f function yaml -> Derived
   */
  template<typename Derived>
    requires std::is_base_of_v<Base, Derived>
  static void add_factory(const std::string & tag, auto && f)
  {
    if (tag.size() < 2 || tag[0] != '!') {
      throw std::invalid_argument("Tag must start with '!' and have at least one additional character");
    }
    if (s_factories.contains(tag)) { throw std::invalid_argument(fmt::format("Duplicate factory tag '{}' added", tag)); }
    s_factories[tag] = [f = std::forward<decltype(f)>(f)](const YAML::Node & yaml) -> std::unique_ptr<Base> {
      return std::make_unique<Derived>(f(yaml));
    };
  }

  /**
   * @brief Remove all factories.
   */
  static void clear_factories() { s_factories.clear(); }

  /**
   * @brief Parse a single tagged object.
   */
  static std::shared_ptr<Base> from_yaml(const YAML::Node & yaml)
  {
    const auto tag = yaml.Tag();
    check_tag(tag);
    const auto & factory = s_factories.at(tag);
    return std::shared_ptr(std::move(factory(yaml)));
  }

  /**
   * @brief Parse a single tagged object.
   */
  static std::unique_ptr<Base> from_yaml_unique(const YAML::Node & yaml)
  {
    const auto tag = yaml.Tag();
    check_tag(tag);
    const auto & factory = s_factories.at(tag);
    return factory(yaml);
  }

private:
  static void check_tag(const std::string & tag)
  {
    if (!s_factories.contains(tag)) {
      const auto factory_tags =
        s_factories | std::views::transform([](const auto x) { return fmt::format("'{}'", x.first); });
      throw std::runtime_error(
        fmt::format("Unknown tag '{}'. Known tags: {}", tag, fmt::join(factory_tags, ", ")));
    }
  }

  static std::unordered_map<std::string, std::function<std::unique_ptr<Base>(const YAML::Node &)>> s_factories;
};

/// @brief Instantiate static member
template<typename Base>
std::unordered_map<std::string, std::function<std::unique_ptr<Base>(const YAML::Node &)>>
  YamlIndustrialPark<Base>::s_factories{};

}  // namespace smooth::calib

namespace YAML {

/**
 * @brief Parser from yaml -> std::shared_ptr<Base> for Base that inherits from YamlIndustrialPark.
 */
template<typename Base>
  requires std::is_base_of_v<smooth::calib::YamlIndustrialPark<Base>, Base>
struct convert<std::shared_ptr<Base>>
{
  static bool decode(const YAML::Node & yaml, std::shared_ptr<Base> & obj)
  {
    obj = Base::from_yaml(yaml);
    return true;
  }
};

/**
 * @brief Parser from yaml -> std::unique_ptr<Base> for Base that inherits from YamlIndustrialPark.
 */
template<typename Base>
  requires std::is_base_of_v<smooth::calib::YamlIndustrialPark<Base>, Base>
struct convert<std::unique_ptr<Base>>
{
  static bool decode(const YAML::Node & yaml, std::unique_ptr<Base> & obj)
  {
    obj = Base::from_yaml_unique(yaml);
    return true;
  }
};

}  // namespace YAML
