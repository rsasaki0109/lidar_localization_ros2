#ifndef LIDAR_LOCALIZATION_SPARSE_SAFE_NDT_HPP_
#define LIDAR_LOCALIZATION_SPARSE_SAFE_NDT_HPP_

#include <pcl/common/transforms.h>
#include <pcl/console/print.h>
#include <pcl/registration/ndt.h>

#include <Eigen/Core>

namespace lidar_localization
{

// PCL's NDT for a target without a usable cell, which a sparse map gives: a cell needs 6
// points. PCL before 1.14 (Foxy, Humble) then searches a tree it has not built, which ends
// the process. Here, as in PCL 1.14, align() does not converge and leaves the guess.
// pclomp's NDT checks this itself.
template<typename PointSource, typename PointTarget>
class SparseSafeNdt : public pcl::NormalDistributionsTransform<PointSource, PointTarget>
{
public:
  using Base = pcl::NormalDistributionsTransform<PointSource, PointTarget>;

  void setInputTarget(const typename pcl::PointCloud<PointTarget>::ConstPtr & cloud) override
  {
    Base::setInputTarget(cloud);
    if (!hasCells()) {
      PCL_ERROR(
        "[NDT] No cell of the map has enough points: scans cannot be aligned to it. "
        "Use a denser map or a larger ndt_resolution.\n");
    }
  }

protected:
  using Base::computeTransformation;

  void computeTransformation(
    pcl::PointCloud<PointSource> & output, const Eigen::Matrix4f & guess) override
  {
    if (hasCells()) {
      Base::computeTransformation(output, guess);
      return;
    }
    this->converged_ = false;
    this->nr_iterations_ = 0;
    this->final_transformation_ = guess;
    pcl::transformPointCloud(output, output, guess);
  }

private:
  bool hasCells()
  {
    const auto cells = this->target_cells_.getCentroids();
    return cells && !cells->empty();
  }
};

}  // namespace lidar_localization

#endif  // LIDAR_LOCALIZATION_SPARSE_SAFE_NDT_HPP_
