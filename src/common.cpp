#include "common.h"
#include <boost/regex.hpp>
#include <pcl/search/kdtree.h>
#include <pcl/pcl_macros.h>

namespace fs = boost::filesystem;

int common::get_label(const std::string& filename)
{
    fs::path path(filename);
    const std::string file = path.filename().string();
    boost::regex regex("\\d+");
    boost::smatch m;
    if ( boost::regex_search(file, m, regex) ) {
        //std::cout << boost::format("label = %1%\n") %m.str();
    }

    int label = 0;
    try {
        label = boost::lexical_cast<int>(m.str());
    } catch (...) {
        label = 0;
    }
    return label;
}


double common::compute_cloud_resolution(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr &cloud)
{
    double res = 0.0;
    int n_points = 0;
    int nres;
    std::vector<int> indices (2);
    std::vector<float> sqr_distances (2);
    pcl::search::KdTree<pcl::PointXYZ> tree;
    tree.setInputCloud (cloud);

    for (std::size_t i = 0; i < cloud->size (); ++i)
    {
        if (!std::isfinite ((*cloud)[i].x) )
        {
            continue;
        }
        //Considering the second neighbor since the first is the point itself.
        nres = tree.nearestKSearch (i, 2, indices, sqr_distances);
        if (nres == 2)
        {
            res += sqrt(sqr_distances[1]);
            ++n_points;
        }
    }
    if (n_points != 0)
    {
        res /= n_points;
    }
    return res;
}

#if(UNIT_TEST)
#define BOOST_TEST_DYN_LINK
#include <boost/test/unit_test.hpp>
#include <boost/filesystem.hpp>
#include <cpplinq.hpp>

namespace
{
    constexpr auto EPSILON = 1.0e-5f;
    

    void test_compute_cloud_resolution()
    {
        auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        constexpr auto POINT_SIZE = 4;
        cloud->points.reserve(POINT_SIZE);
        cloud->points.emplace_back(0, 0, 1.0);
        cloud->points.emplace_back(0, 1.0, 0);
        cloud->points.emplace_back(1.0, 0, 0);
        auto resolution = common::compute_cloud_resolution(cloud);
        BOOST_CHECK_CLOSE(resolution, std::sqrt(2.0), EPSILON);
    }
}

BOOST_AUTO_TEST_CASE(TEST_common)
{
    std::cout << "common\n";
    test_compute_cloud_resolution();
}

#endif // UNIT_TEST
