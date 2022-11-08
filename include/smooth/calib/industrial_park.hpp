// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <functional>
#include <memory>
#include <unordered_map>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace smooth::calib {

// \cond
namespace detail {
void add_tag(const std::string & tag, std::size_t num, std::unordered_map<std::string, std::size_t> & map);
std::size_t tag_index(const std::string & tag, const std::unordered_map<std::string, std::size_t> & map);
}  // namespace detail
// \endcond

/**
 * @brief A YamlIndustrialPark is a collection of Yaml factories.
 *
 * Use this class to make a type parseble from YAML with tag dispatch.
 *
 * Example:
 * @code
 * struct MyBase {};
 * struct MyDerived1 : public MyBase {};
 * struct MyDerived2 : public MyBase {};
 *
 * # Add factories
 * YamlIndustrialPark<MyClass>::AddCastFactory<MyDerived1>("!tag1");
 * YamlIndustrialPark<MyClass>::AddCastFactory<MyDerived2>("!tag2");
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
   * must be valid. If this is not the case, use AddFactory() and provide a custom function.
   */
  template<typename Derived>
    requires std::is_base_of_v<Base, Derived>
  static void AddCastFactory(const std::string & tag)
  {
    s_factories.push_back(
      [](const YAML::Node & yaml) -> std::unique_ptr<Base> { return std::make_unique<Derived>(yaml.as<Derived>()); });
    detail::add_tag(tag, s_factories.size() - 1, s_tags);
  }

  /**
   * @brief Add an implicit factory to the park.
   *
   * @param tag factory yaml tag
   *
   * Requires that yaml is directly convertible to Config, i.e.
   * > yaml.as<Config>();
   * must be valid, and that Derived can be constructed from Config. If this is not the case, use AddFactory() and
   * provide a custom function.
   */
  template<typename Config, typename Derived>
    requires std::is_base_of_v<Base, Derived>
  static void AddConfigFactory(const std::string & tag)
  {
    s_factories.push_back(
      [](const YAML::Node & yaml) -> std::unique_ptr<Base> { return std::make_unique<Derived>(yaml.as<Config>()); });
    detail::add_tag(tag, s_factories.size() - 1, s_tags);
  }

  /**
   * @brief Add an explicit factory to the park.
   *
   * @param tag factory yaml tag
   * @param f function yaml -> Derived
   */
  template<typename Derived>
    requires std::is_base_of_v<Base, Derived>
  static void AddFactory(const std::string & tag, auto && f)
  {
    s_factories.push_back([f = std::forward<decltype(f)>(f)](const YAML::Node & yaml) -> std::unique_ptr<Base> {
      return std::make_unique<Derived>(f(yaml));
    });
    detail::add_tag(tag, s_factories.size() - 1, s_tags);
  }

  /**
   * @brief Remove all factories.
   */
  static void ClearFactories()
  {
    s_tags.clear();
    s_factories.clear();
  }

  /**
   * @brief Parse a single tagged object.
   */
  static std::shared_ptr<Base> FromYaml(const YAML::Node & yaml)
  {
    const auto & factory = s_factories[detail::tag_index(yaml.Tag(), s_tags)];
    return std::shared_ptr(std::move(factory(yaml)));
  }

  /**
   * @brief Parse a single tagged object.
   */
  static std::unique_ptr<Base> FromYamlUnique(const YAML::Node & yaml)
  {
    const auto & factory = s_factories[detail::tag_index(yaml.Tag(), s_tags)];
    return factory(yaml);
  }

private:
  static std::unordered_map<std::string, std::size_t> s_tags;
  static std::vector<std::function<std::unique_ptr<Base>(const YAML::Node &)>> s_factories;
};

/// @brief Instantiate static members
template<typename Base>
std::unordered_map<std::string, std::size_t> YamlIndustrialPark<Base>::s_tags{};
template<typename Base>
std::vector<std::function<std::unique_ptr<Base>(const YAML::Node &)>> YamlIndustrialPark<Base>::s_factories{};

}  // namespace smooth::calib

namespace YAML {

/**
 * @brief Parser from yaml -> std::shared_ptr<Base> using YamlIndustrialPark<Base>.
 */
template<typename Base>
struct convert<std::shared_ptr<Base>>
{
  static bool decode(const YAML::Node & yaml, std::shared_ptr<Base> & obj)
  {
    obj = smooth::calib::YamlIndustrialPark<Base>::FromYaml(yaml);
    return true;
  }
};

/**
 * @brief Parser from yaml -> std::unique_ptr<Base> using YamlIndustrialPark<Base>.
 */
template<typename Base>
struct convert<std::unique_ptr<Base>>
{
  static bool decode(const YAML::Node & yaml, std::unique_ptr<Base> & obj)
  {
    obj = smooth::calib::YamlIndustrialPark<Base>::FromYamlUnique(yaml);
    return true;
  }
};

}  // namespace YAML
