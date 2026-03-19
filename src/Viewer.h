#ifndef Viewer_INCLUDE_H
#define Viewer_INCLUDE_H

#include <opencv2/imgproc/imgproc.hpp>
#include "ObjectLoader.h"
#include "RangeImageGeneratorParameters.h"

class Viewer
{
public:
    enum ViewPointsMode
    {
        Four,
        Six,
        Twelve,
        Twenty,
    };

    const static std::string GeneratorMode_;
    const static std::string FreeMode_;
    
    const static std::string DepthPhase_;
    const static std::string NormalPhase_;

    //! depth buffer
    static std::vector<float> depth_buffer_;
    
    static bool is_generator()
    {
        return params_.mode_ == GeneratorMode_ || params_.mode_ == FreeMode_;
    }
    
    static bool is_depth()
    {
        return params_.phase_ == DepthPhase_;
    }

    //! used for the acceleration of drawing
    static std::vector<cv::Point3f> interleaved_array_;

    //! size of the view used for displaying an object
    static cv::Point3i SpaceSize_;

    /*! 
        @brief create interleaved arrays to accelerate the drawing speed
     */
    static void create_interleaved_arrays(
        const std::vector<ObjectLoader::Triangle>&  triangles
    );

    /*!
        @brief execute OpenGL
     */
    static void execute_opengl(int argc, char* argv[]);

    static void set_params(const RangeImageGeneratorParameters& params);

    static void load_viewpoints(ViewPointsMode mode);
    static void load_dynamic_viewpoints(int longitude_size, int latitude_size);

private:
    static RangeImageGeneratorParameters params_;
    static std::vector<double> thetas_;
    static std::vector<double> phis_;

    //! rotation angles
    static std::vector<cv::Point2d> angles_;

    //! used to change a view point
    static double incremental_point_of_view_;

    //! angle around x axis
    static double x_angle_;
                
    //! angle around y axis
    static double y_angle_;

    //! used for creating multiview range images
    static std::vector<cv::Point3d> rotation_axises_;

    //! used for creating multiview range images
    static std::vector<double>      rotation_angles_;

    //! control whether the depth image is extracted or not
    static bool extracts_depth_image_;

    //! a 4x4 matrix to move objects to the center of the viewer
    static double translation_matrix_[16];

    //! REWRITE!!!!
    static int count_;

    //! the number of vertices to draw
    static int vertex_size_;

    //! image buffer
    static std::vector<std::uint8_t> color_buffer_;

    //! depth image index
    static int depth_image_index_;

private:
    static void set_translation_matrix();
    static void set_translation_row(int index, double v0, double v1, double v2, double v3);
    static void draw_coordinate_axis(double length);
    static void cylinger_along_y_axis(double radius, double length, int num, const float color[]);
    static void cylinger_along_z_axis(double radius, double length, int num, const float color[]);
    static void cylinger_along_x_axis(double radius, double length, int num, const float color[]);
    static void display_object(const double* matrix);
    static void display_object_(const double* matrix);
    static void origin(double radius, double slices, double stacks, const float color[]);
    static void load_viewpoints_core(const std::vector<cv::Point3d>& directions);

    /*!
        @brief extract a depth image
     */
    static void extract_depth_image();
    static void extract_normal_image();
    //static const cv::Mat convert_to_8UC1_image();

    //! callback for OpenGL
    static void display();
};

#endif // Viewer_INCLUDE_H
