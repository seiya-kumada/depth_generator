#include "ObjectLoader.h"
#include "Message.h"
#include "common.h"
#include <assimp/scene.h>
#include <boost/range/algorithm/for_each.hpp>
#include <boost/range/algorithm/transform.hpp>
#include <boost/range/combine.hpp>
#include <boost/format.hpp>
#include <memory>
#include <boost/range/numeric.hpp>
#include <pcl/features/normal_3d.h>
#include <cpplinq.hpp>

ObjectLoader::ObjectLoader()
    : importer_(std::make_unique<Assimp::Importer>())
    , vertices_()
    , normals_()
    , left_top_front_corner_()
    , right_bottom_back_corner_()
    , triangles_()
{}

void ObjectLoader::read_from_file(const std::string& filename, double number)
{
    const aiScene* scene = importer_->ReadFile(filename.c_str(), 0);
    if ( !scene ) {
        const std::string error_message = std::string(importer_->GetErrorString());
        const std::string message = (boost::format(">> unable to read file(%1%)") %error_message).str();
        throw std::runtime_error(message);
    }
    
    extract_scene(scene, number);
}

namespace
{
    const int VertexSizeOfTriangle = 3;
    inline void initialize_corner_point(cv::Point3d& p, double initial_value)
    {
        p.x = initial_value;
        p.y = initial_value;
        p.z = initial_value;
    }

    inline void set_range(double& first, double& second, double value)
    {
        if ( first > value ) {
                first = value;
        }
        if ( second < value ) {
                second = value;
        }
    }
}

void ObjectLoader::decide_range(const aiVector3D& p)
{
    set_range(left_top_front_corner_.x, right_bottom_back_corner_.x, p.x);
    set_range(left_top_front_corner_.y, right_bottom_back_corner_.y, p.y);
    set_range(left_top_front_corner_.z, right_bottom_back_corner_.z, p.z);
}

namespace cv
{
    constexpr double EPSILON = 1.0e-10;
    inline bool separates(double l, double r)
    {
        const auto d = std::abs(l - r);
        return d >= EPSILON;
    }
    
    inline bool operator<(const cv::Point3d& lhs, const cv::Point3d& rhs)
    {
        const auto lx = lhs.x;
        const auto rx = rhs.x;
        if ( separates(lx, rx) ) {
            return lx < rx;
        }
        
        const auto ly = lhs.y;
        const auto ry = rhs.y;
        if ( separates(ly, ry) ) {
           return ly < ry;
        }
        
        const auto lz = lhs.z;
        const auto rz = rhs.z;
        if ( separates(lz, rz) ) {
           return lz < rz;
        }

        return false;
    }
}

namespace
{
    // test ok
    inline decltype(auto) convert_format(const pcl::PointCloud<pcl::Normal>::ConstPtr& normal)
    {
        auto dst = std::vector<cv::Point3d>(normal->points.size());
        boost::transform(normal->points, std::begin(dst), [](const auto& p){ return cv::Point3d(p.data_n[0], p.data_n[1], p.data_n[2]); });
        return dst;
    }
    
    // test ok
    inline decltype(auto) unique_points(const std::vector<cv::Point3d>& points)
    {
        std::cout << "before unique: points: " << points.size() << std::endl;
        std::set<cv::Point3d> tmp(std::begin(points), std::end(points));
        auto dst = std::vector<cv::Point3d>{std::begin(tmp), std::end(tmp)};
        std::cout << "after unique: points: " << dst.size() << std::endl;
        return dst;
    }

    // test ok
    inline decltype(auto) convert_format(const std::vector<cv::Point3d>& points)
    {
        auto dst = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        dst->points.resize(points.size());
        boost::transform(points, std::begin(dst->points), [](const auto& p){ return pcl::PointXYZ(p.x, p.y, p.z); });
        return dst;
    }
    
    inline double calculate_searching_radius(const std::vector<cv::Point3d>& ps, double number)
    {
        auto tmp = unique_points(ps);
        const auto average_distance = common::compute_cloud_resolution(convert_format(tmp)); // average distance between two points
        const auto radius = average_distance * number;
        std::cout << "searching radius: " << radius << std::endl;
        return radius;
    }
    
    // constexpr int UPPER_LIMIT = 9999999;
    
    // calcualte normals from points
    decltype(auto) calculate_normals(const std::vector<cv::Point3d>& ps, double number)
    {
        auto cloud = convert_format(ps);
        
        // create the normal estimation class and pass the input dataset to it.
        auto estimation = std::make_shared<pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal>>();
        estimation->setInputCloud(cloud);
        
        // create an empty kdtree representation and pass it the normal estimation object.
        auto kdtree = std::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();
        
        estimation->setSearchMethod(kdtree);
        
        // set searching radius
        auto radius = calculate_searching_radius(ps, number);
        estimation->setRadiusSearch(radius);
        // if (cloud->size() >= UPPER_LIMIT)
        // {
        //     const std::string message = (boost::format("ERROR too much points to calculate normal vector(%1%)") %cloud->size()).str();
        //     throw std::runtime_error(message);
        // }
        const auto cloud_normals = std::make_shared<pcl::PointCloud<pcl::Normal>>();
        estimation->compute(*cloud_normals);
        
        if ( cloud_normals->points.size() != cloud->points.size() ) {
            throw std::runtime_error("unable to calculate normals");
        }

        return convert_format(cloud_normals);
    }
}

void ObjectLoader::extract_scene(const aiScene* scene, double number)
{
    MESSAGE(">> scene->mNumMeshes: ", scene->mNumMeshes);
    if ( scene->mNumMeshes != 1 ) {
            throw std::runtime_error("scene->mNumMeshes must be 1");
    }
                
    const aiMesh* mesh = scene->mMeshes[0];
    if ( mesh->mVertices == nullptr ) {
        throw std::runtime_error("mesh->mVertices is null!");
    }
    
    const auto exists_normals = false; // mesh->mNormals != nullptr;
    
    const std::size_t vertex_size = mesh->mNumVertices;
    MESSAGE(">> mesh->mNumVertices: ", mesh->mNumVertices);

    vertices_.clear();
    vertices_.reserve(vertex_size);
        
    normals_.clear();
    normals_.reserve(vertex_size);

    initialize_corner_point(left_top_front_corner_, std::numeric_limits<float>::max());
    initialize_corner_point(right_bottom_back_corner_, -std::numeric_limits<float>::max());
          
    for ( std::size_t i = 0 ; i < vertex_size; i += VertexSizeOfTriangle ) {
        
        const auto& p0 = mesh->mVertices[i + 0];
        const auto& p1 = mesh->mVertices[i + 1];
        const auto& p2 = mesh->mVertices[i + 2];
                
        decide_range(p0);
        decide_range(p1);
        decide_range(p2);
                
        vertices_.emplace_back(p0.x, p0.y, p0.z);
        vertices_.emplace_back(p1.x, p1.y, p1.z);
        vertices_.emplace_back(p2.x, p2.y, p2.z);
        
        if ( !exists_normals ) {
            continue;
        }
        
        const auto& n0 = mesh->mNormals[i + 0];
        const auto& n1 = mesh->mNormals[i + 1];
        const auto& n2 = mesh->mNormals[i + 2];
                        
        normals_.emplace_back(n0.x, n0.y, n0.z);
        normals_.emplace_back(n1.x, n1.y, n1.z);
        normals_.emplace_back(n2.x, n2.y, n2.z);
    }
    if ( !exists_normals ) {
        std::cout << "calculate normals\n";
        normals_ = calculate_normals(vertices_, number);
    }
    
    MESSAGE(">> vertices_.size(): ", vertices_.size());
    MESSAGE(">> normals_.size(): ", normals_.size());
    MESSAGE(">> left:   ", left_top_front_corner_.x);
    MESSAGE(">> top:    ", left_top_front_corner_.y);
    MESSAGE(">> front:  ", left_top_front_corner_.z);
    MESSAGE(">> right:  ", right_bottom_back_corner_.x);
    MESSAGE(">> bottom: ", right_bottom_back_corner_.y);
    MESSAGE(">> back:   ", right_bottom_back_corner_.z);
}

namespace
{
    inline void scale_corner_point(cv::Point3d& p, double scale)
    {
        p.x *= scale;
        p.y *= scale;
        p.z *= scale;
    }
}

void ObjectLoader::scale_scene(double standard_length)
{
    const double width  = get_width_along_x();
    const double height = get_width_along_y();
    const double depth  = get_width_along_z();
        
    const double max_length = std::max(width, std::max(height, depth));
    const double scale      = standard_length / max_length;
        
    boost::for_each(vertices_,
            [&](cv::Point3d& p)
            {
                    p.x *= scale;
                    p.y *= scale;
                    p.z *= scale;
            }
    );

    scale_corner_point(left_top_front_corner_, scale);
    scale_corner_point(right_bottom_back_corner_, scale);
}

namespace
{
    inline void move_corner_point(cv::Point3d& p, double x_distance, double y_distance, double z_distance)
    {
        p.x += x_distance;
        p.y += y_distance;
        p.z += z_distance;
    }
}

void ObjectLoader::move_to_center(const cv::Point3d& center)
{
    const cv::Point3d centroid = calculate_centroid();
    const double x_distance = center.x - centroid.x;
    const double y_distance = center.y - centroid.y;
    const double z_distance = center.z - centroid.z;
        
    boost::for_each(vertices_, [&](cv::Point3d& v){
        v.x += x_distance;
        v.y += y_distance;
        v.z += z_distance;    
    });

    move_corner_point(left_top_front_corner_, x_distance, y_distance, z_distance);
    move_corner_point(right_bottom_back_corner_, x_distance, y_distance, z_distance);
}

namespace
{
    inline double calculate_area(const cv::Point3d& a, const cv::Point3d& b, const cv::Point3d& c)
    {
        const auto ac = c - a;
        const auto ab = b - a;
        const auto s = ac.cross(ab);
        return std::sqrt(s.dot(s)) * 0.5;
    }
}

const cv::Point3d ObjectLoader::calculate_centroid() const
{
    auto area_sum = 0.0;
    auto centroid_sum = cv::Point3d(0.0, 0.0, 0.0);
    boost::for_each(triangles_, [&](const Triangle& triangle) {
        const auto& a = *triangle.vertices_[0];
        const auto& b = *triangle.vertices_[1];
        const auto& c = *triangle.vertices_[2];
        const auto area = calculate_area(a, b, c);
        area_sum += area;
        centroid_sum += (area / 3.0) * (a + b + c);
    });
    return (1.0 / area_sum) * centroid_sum;
}

namespace
{
    /*!
        @brief contruct a triangle from three vertices and one normal.
        @param[in]  vertices container for vertices
        @param[in]  normals container for normals
        @param[out] triangles container for triangles
     */
    void construct_triangles(
        const std::vector<cv::Point3d>&         vertices,
        const std::vector<cv::Point3d>&         normals,
        std::vector<ObjectLoader::Triangle>&    triangles
    ) {
        const std::size_t vertex_size = vertices.size();
        triangles.reserve(vertex_size / VertexSizeOfTriangle);
        for ( std::size_t i = 0; i < vertex_size; i += VertexSizeOfTriangle ) {
            const auto& v0 = vertices[i + 0];
            const auto& v1 = vertices[i + 1];
            const auto& v2 = vertices[i + 2];
            const auto& n0 = normals[i + 0];
            const auto& n1 = normals[i + 1];
            const auto& n2 = normals[i + 2];
            const ObjectLoader::Triangle triangle = { {&v0, &v1, &v2}, {&n0, &n1, &n2} };
            triangles.push_back(std::move(triangle));
        }
    }
}

void ObjectLoader::create_triangles()
{
    triangles_.clear();
    construct_triangles(vertices_, normals_, triangles_);
}

#if(UNIT_TEST)
#define BOOST_TEST_DYN_LINK
#include <boost/test/unit_test.hpp>
#include <iostream>
#include <boost/range/combine.hpp>

namespace
{
    constexpr double EPSILON = 1.0e-7;

    void check(const pcl::PointXYZ& a, const cv::Point3d& b)
    {
        auto ax = a.x;
        auto ay = a.y;
        auto az = a.z;
        auto bx = b.x;
        auto by = b.y;
        auto bz = b.z;
        
        BOOST_CHECK(std::abs(ax - bx) < EPSILON);
        BOOST_CHECK(std::abs(ay - by) < EPSILON);
        BOOST_CHECK(std::abs(az - bz) < EPSILON);
    }
    
    void check(const cv::Point3d& a, const pcl::Normal& b)
    {
        auto ax = a.x;
        auto ay = a.y;
        auto az = a.z;
        auto bx = b.data_n[0];
        auto by = b.data_n[1];
        auto bz = b.data_n[2];
        BOOST_CHECK_CLOSE(ax, bx, EPSILON);
        BOOST_CHECK_CLOSE(ay, by, EPSILON);
        BOOST_CHECK_CLOSE(az, bz, EPSILON);
    }
    
    void test_convert_format_0()
    {
        auto normals = std::make_shared<pcl::PointCloud<pcl::Normal>>();
        normals->points.reserve(3);
        normals->points.emplace_back(1.2, 1, 2);
        normals->points.emplace_back(1, 2.2, 1);
        normals->points.emplace_back(2, 1, 1.2);
        auto dst = convert_format(normals);
        boost::for_each(boost::combine(dst, normals->points), [](const boost::tuple<cv::Point3d, pcl::Normal>& pair){
            check(boost::get<0>(pair), boost::get<1>(pair));
        });
    }
    
    void test_convert_format_1()
    {
        //const std::vector<cv::Point3d>& points)
        const auto points = std::vector<cv::Point3d>{
            {3.1, 1.45, 4.5},
            {1, 1, 1.3},
            {2, 2.6, 2}
        };
        
        auto dst = convert_format(points);
        boost::for_each(boost::combine(dst->points, points), [](const boost::tuple<pcl::PointXYZ, cv::Point3d>& pair){
            check(boost::get<0>(pair), boost::get<1>(pair));
        });
    }
    
    void test_unique_points()
    {
        const auto points = std::vector<cv::Point3d>{
            {3.1, 1.45, 4.5},
            {3.1, 1.45, 4.5},
            {3.1, 1.45, 4.5},
            {1, 1.45, 4.5},
        };

        auto dst = unique_points(points);
        BOOST_CHECK(2 == dst.size());
    }
    
}

BOOST_AUTO_TEST_CASE(TEST_ObjectLoader)
{
    std::cout << "ObjectLoader\n";
    test_convert_format_0();
    test_convert_format_1();
    test_unique_points();
}
#endif // UNIT_TEST
