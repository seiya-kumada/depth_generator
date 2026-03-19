#ifndef ObjectLoader_INCLUDE_H
#define ObjectLoader_INCLUDE_H

#include <boost/cstdint.hpp>
#include <boost/noncopyable.hpp>
#include <assimp/Importer.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <vector>
#include <memory>

/*!
    @brief load a 3D object from a file. 
 */
class ObjectLoader : private boost::noncopyable
{
public:
    /*!
        @brief represent a triangle.
     */
    struct Triangle
    {
        const cv::Point3d* vertices_[3];
//        const cv::Point3d* normal_;
        const cv::Point3d* normals_[3];
    };

    ObjectLoader();
    
    void read_from_file(const std::string& filename, double number);
    const std::vector<cv::Point3d>& get_vertices() const { return vertices_; }
    const std::vector<cv::Point3d>& get_normals() const { return normals_; }
    const std::vector<Triangle>& get_triangles() const { return triangles_; }

    void scale_scene(double max_length);
    void move_to_center(const cv::Point3d& center);
    void create_triangles();

private:
    void extract_scene(const aiScene* scene, double number);

    std::unique_ptr<Assimp::Importer>   importer_;
    std::vector<cv::Point3d>            vertices_;
    std::vector<cv::Point3d>            normals_;

    //! left-top-front corner of the bounding box of an object
    cv::Point3d                         left_top_front_corner_;

    //! right-bottom-back corner of the bounding box of an object
    cv::Point3d                         right_bottom_back_corner_;

    std::vector<Triangle> triangles_;

    void decide_range(const aiVector3D& p);
    

    const double get_width_along_x() const
    {
        return right_bottom_back_corner_.x - left_top_front_corner_.x;
    }
    
    const double get_width_along_y() const
    {
        return right_bottom_back_corner_.y - left_top_front_corner_.y;
    }

    const double get_width_along_z() const
    {
        return right_bottom_back_corner_.z - left_top_front_corner_.z;
    }

    const cv::Point3d calculate_centroid() const;

};

#endif // ObjectLoader_INCLUDE_H
