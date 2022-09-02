// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <chrono>
#include <numbers>

#include <boost/hana/adapt_struct.hpp>
#include <gtest/gtest.h>
#include <smooth/se3.hpp>
#include <yaml-cpp/yaml.h>

#include "smooth/calib/detail/yaml_impl.hpp"
#include "smooth/calib/industrial_park.hpp"
#include "smooth/calib/yaml.hpp"

using namespace std::chrono_literals;

TEST(Yaml, Vec3d)
{
  ASSERT_TRUE(YAML::Load("[1., 2., 3.]").as<Eigen::Vector3d>().isApprox(Eigen::Vector3d{1, 2, 3}));
  ASSERT_TRUE(YAML::Load("[1., 2., 3., 4.]").as<Eigen::Vector4d>().isApprox(Eigen::Vector4d{1, 2, 3, 4}));
}

TEST(Yaml, chrono)
{
  ASSERT_EQ(YAML::Load("5ns").as<std::chrono::nanoseconds>(), 5ns);
  ASSERT_EQ(YAML::Load("5ns").as<std::chrono::hours>(), 0h);  // casts away precision..
  ASSERT_EQ(YAML::Load("5us").as<std::chrono::microseconds>(), 5us);
  ASSERT_EQ(YAML::Load("5ms").as<std::chrono::milliseconds>(), 5ms);
  ASSERT_EQ(YAML::Load("5s").as<std::chrono::seconds>(), 5s);
  ASSERT_EQ(YAML::Load("5m").as<std::chrono::minutes>(), 300s);
  ASSERT_EQ(YAML::Load("5h").as<std::chrono::hours>(), 5h);
  ASSERT_EQ(YAML::Load("5h").as<std::chrono::nanoseconds>(), 5h);
}

TEST(Yaml, path) { ASSERT_EQ(YAML::Load("my/file").as<std::filesystem::path>(), std::filesystem::path("my/file")); }

TEST(Yaml, Optional)
{
  ASSERT_EQ(YAML::Load("null").as<std::optional<int>>(), std::nullopt);
  ASSERT_EQ(YAML::Load("~").as<std::optional<int>>(), std::nullopt);
  ASSERT_EQ(YAML::Load("123").as<std::optional<int>>(), 123);
}

using MyVariant = std::variant<double, std::string, int>;

template<>
struct YAML::variant_type_names<MyVariant>
{
  inline static const std::unordered_map<std::string, MyVariant> value{
    {"!double", double{}},
    {"!string", std::string{}},
    {"!int", int{}},
  };
};

TEST(Yaml, Variant)
{
  const auto x = YAML::Load("!double 3.14").as<MyVariant>();
  ASSERT_EQ(x.index(), 0);
  ASSERT_DOUBLE_EQ(std::get<double>(x), 3.14);

  const auto y = YAML::Load("!string 3.14").as<MyVariant>();
  ASSERT_EQ(y.index(), 1);
  ASSERT_EQ(std::get<std::string>(y), "3.14");

  const auto z = YAML::Load("!int 3").as<MyVariant>();
  ASSERT_EQ(z.index(), 2);
  ASSERT_EQ(std::get<int>(z), 3);
}

TEST(Yaml, VectorOfVariant)
{
  const std::string yaml_str = R"(
- !double
  3.14
- !int
  3
- !string
  3.14
- !double
  6.14
)";

  const auto data = YAML::Load(yaml_str).as<std::vector<MyVariant>>();

  ASSERT_EQ(data.size(), 4);
  ASSERT_EQ(data[0].index(), 0);
  ASSERT_DOUBLE_EQ(std::get<double>(data[0]), 3.14);
  ASSERT_EQ(data[1].index(), 2);
  ASSERT_EQ(std::get<int>(data[1]), 3);
  ASSERT_EQ(data[2].index(), 1);
  ASSERT_EQ(std::get<std::string>(data[2]), "3.14");
  ASSERT_EQ(data[3].index(), 0);
  ASSERT_DOUBLE_EQ(std::get<double>(data[3]), 6.14);
}

TEST(Yaml, MapOfVariant)
{
  const std::string yaml_str = R"(
first_item: !double
            3.14
second_item: !int
             3
third_item: !string
  3.14
fourth_item: !double 6.14
)";

  const auto data = YAML::Load(yaml_str).as<std::unordered_map<std::string, MyVariant>>();

  ASSERT_EQ(data.size(), 4);
  ASSERT_EQ(data.at("first_item").index(), 0);
  ASSERT_DOUBLE_EQ(std::get<double>(data.at("first_item")), 3.14);
  ASSERT_EQ(data.at("second_item").index(), 2);
  ASSERT_EQ(std::get<int>(data.at("second_item")), 3);
  ASSERT_EQ(data.at("third_item").index(), 1);
  ASSERT_EQ(std::get<std::string>(data.at("third_item")), "3.14");
  ASSERT_EQ(data.at("fourth_item").index(), 0);
  ASSERT_DOUBLE_EQ(std::get<double>(data.at("fourth_item")), 6.14);
}

TEST(Yaml, ScopedEnum)
{
  enum class MyEnum { ENUM1, ENUM2 };
  auto x = YAML::Load("ENUM1").as<MyEnum>();
  ASSERT_EQ(x, MyEnum::ENUM1);
  auto y = YAML::Load("ENUM2").as<MyEnum>();
  ASSERT_EQ(y, MyEnum::ENUM2);

  ASSERT_ANY_THROW(YAML::Load("ENUM3").as<MyEnum>());
}

struct MyStruct
{
  MyVariant member1;
  std::vector<MyVariant> member2;
  std::optional<std::string> member3;
  Eigen::Vector3d member4;
  smooth::SE3d member5;
};

BOOST_HANA_ADAPT_STRUCT(MyStruct, member1, member2, member3, member4, member5);

TEST(Yaml, BoostHanaStruct)
{
  const std::string yaml_str = R"(
member1: !string
  hello
member2:
  - !int
    5
  - !int
    6
member3: null
member4: [1, 2, 3]
member5:
  x: 1.2
  y: 2.3
  z: 3.4
  qx: -0.5
  qy: 0.5
  qz: -0.5
  qw: 0.5
)";

  const auto data = YAML::Load(yaml_str).as<MyStruct>();

  ASSERT_EQ(data.member1, MyVariant("hello"));
  ASSERT_EQ(data.member2.size(), 2);
  ASSERT_EQ(data.member2[0], MyVariant(5));
  ASSERT_EQ(data.member2[1], MyVariant(6));
  ASSERT_EQ(data.member3, std::nullopt);
  ASSERT_TRUE(data.member4.isApprox(Eigen::Vector3d{1, 2, 3}));
  ASSERT_TRUE(data.member5.isApprox(smooth::SE3d{
    smooth::SO3d{Eigen::Quaterniond{0.5, -0.5, 0.5, -0.5}},
    Eigen::Vector3d{1.2, 2.3, 3.4},
  }));
}

struct MyClass
{
  virtual ~MyClass() = default;

  virtual std::string id() const = 0;
};

struct MyDerived1 : public MyClass
{
  BOOST_HANA_DEFINE_STRUCT(MyDerived1, (std::string, a), (int, b));

  std::string id() const override { return "my_class1"; }
};

struct MyDerived2 : public MyClass
{
  BOOST_HANA_DEFINE_STRUCT(MyDerived2, (double, c));

  std::string id() const override { return "my_class2"; }
};

class IndustrialParkTest : public ::testing::Test
{
  void SetUp() override
  {
    smooth::calib::YamlIndustrialPark<MyClass>::ClearFactories();
    smooth::calib::YamlIndustrialPark<MyClass>::AddCastFactory<MyDerived1>("!tag1");
    smooth::calib::YamlIndustrialPark<MyClass>::AddCastFactory<MyDerived2>("!tag2");
    smooth::calib::YamlIndustrialPark<MyClass>::AddFactory<MyDerived1>("!tag3", [](const YAML::Node & yaml) {
      MyDerived1 ret;
      ret.a = yaml["a"].as<std::string>();
      ret.b = -1;
      return ret;
    });
  }
};

TEST_F(IndustrialParkTest, Basic)
{
  const std::string yaml_str = R"(
!tag1
a: hello
b: 27
)";

  std::shared_ptr<MyClass> x = YAML::Load(yaml_str).as<std::shared_ptr<MyClass>>();
  ASSERT_NE(std::dynamic_pointer_cast<MyDerived1>(x), nullptr);
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(x)->a, "hello");
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(x)->b, 27);
}

TEST_F(IndustrialParkTest, Vec)
{
  const std::string yaml_str = R"(
- !tag1
  a: hello
  b: 27
- !tag1
  a: bye
  b: 1
- !tag2
  c: 1.2
- !tag3
  a: good
  b: 1234
)";

  const auto data = YAML::Load(yaml_str).as<std::vector<std::shared_ptr<MyClass>>>();

  ASSERT_EQ(data.size(), 4);
  ASSERT_NE(std::dynamic_pointer_cast<MyDerived1>(data[0]), nullptr);
  ASSERT_NE(std::dynamic_pointer_cast<MyDerived1>(data[1]), nullptr);
  ASSERT_NE(std::dynamic_pointer_cast<MyDerived2>(data[2]), nullptr);
  ASSERT_NE(std::dynamic_pointer_cast<MyDerived1>(data[3]), nullptr);

  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(data[0])->a, "hello");
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(data[0])->b, 27);
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(data[1])->a, "bye");
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(data[1])->b, 1);
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived2>(data[2])->c, 1.2);
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(data[3])->a, "good");
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(data[3])->b, -1);

  const auto data_un = YAML::Load(yaml_str).as<std::vector<std::unique_ptr<MyClass>>>();

  ASSERT_EQ(data_un.size(), 4);

  ASSERT_EQ(data_un[0]->id(), "my_class1");
  ASSERT_EQ(data_un[1]->id(), "my_class1");
  ASSERT_EQ(data_un[2]->id(), "my_class2");
  ASSERT_EQ(data_un[3]->id(), "my_class1");
}

TEST_F(IndustrialParkTest, Map)
{
  const std::string yaml_str = R"(
obj1: !tag1
      a: hello
      b: 27
obj2: !tag1
      a: bye
      b: 1
obj3: !tag2
      c: 1.2
obj4: !tag3
      a: good
      b: 1234
)";

  const auto data = YAML::Load(yaml_str).as<std::unordered_map<std::string, std::shared_ptr<MyClass>>>();

  ASSERT_EQ(data.size(), 4);
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(data.at("obj1"))->a, "hello");
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(data.at("obj1"))->b, 27);
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(data.at("obj2"))->a, "bye");
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(data.at("obj2"))->b, 1);
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived2>(data.at("obj3"))->c, 1.2);
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(data.at("obj4"))->a, "good");
  ASSERT_EQ(std::dynamic_pointer_cast<MyDerived1>(data.at("obj4"))->b, -1);
}
