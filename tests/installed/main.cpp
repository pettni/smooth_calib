#include <smooth/calib/algebra/exprs/expr_base.hpp>
#include <smooth/calib/data/rosbag_topic_readers.hpp>
#include <smooth/calib/losses/huber.hpp>

int main()
{
  return smooth::calib::HuberLoss{}(0.) == 0. ? 0 : 1;
}
