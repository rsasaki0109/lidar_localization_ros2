#ifndef LIDAR_LOCALIZATION_SPARSE_SAFE_NDT_HPP_
#define LIDAR_LOCALIZATION_SPARSE_SAFE_NDT_HPP_

#include <pcl/common/transforms.h>
#include <pcl/console/print.h>

#include <Eigen/Core>

namespace lidar_localization
{

// An NDT (PCL's or pclomp's) for a target without a usable cell, which a sparse map gives:
// a cell needs 6 points. PCL before 1.14 (Foxy, Humble) then searches a tree it has not
// built, which ends the process, and pclomp reports the guess as converged. Here, as in
// PCL 1.14, align() does not converge and leaves the guess.
template<typename Ndt>
class SparseSafeNdt : public Ndt
{
public:
  void setInputTarget(const typename Ndt::PointCloudTargetConstPtr & cloud) override
  {
    Ndt::setInputTarget(cloud);
    if (!hasCells()) {
      PCL_ERROR(
        "[NDT] No cell of the map has enough points: scans cannot be aligned to it. "
        "Use a denser map or a larger ndt_resolution.\n");
    }
  }

protected:
  using Ndt::computeTransformation;

  void computeTransformation(
    typename Ndt::PointCloudSource & output, const Eigen::Matrix4f & guess) override
  {
    if (hasCells()) {
      Ndt::computeTransformation(output, guess);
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
