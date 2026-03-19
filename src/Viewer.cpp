#include "Viewer.h"

#include <GL/osmesa.h>
#include <GL/glut.h>
#include <boost/range/algorithm/for_each.hpp>
#include <fstream>
#include <boost/algorithm/string.hpp>
#include <boost/lexical_cast.hpp>
#include "MatrixStack.h"
#include "ClientStateCapability.h"
#include "GeometryDescriptor.h"
#include <boost/math/constants/constants.hpp>
#include <boost/algorithm/minmax_element.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <array>
#include <limits>
#include <boost/filesystem.hpp>
#include <boost/range/iterator_range.hpp>
#include <boost/range/algorithm/copy.hpp>
#include <boost/range/adaptor/transformed.hpp>
#include <tuple>

namespace fs = boost::filesystem;

namespace
{
    //! field of view (fov) along y axis
    const double FovY = 46.0;

    const int WindowWidth  = 400;
    const int WindowHeight = 400;
    const int WindowDepth  = 400;

    //! light settings
    const GLfloat LightAmbient[]  = { 0.0f, 0.0f, 0.0f, 1.0f };
    const GLfloat LightDiffuse[]  = { 1.0f, 1.0f, 1.0f, 1.0f };
    const GLfloat LightSpecular[] = { 1.0f, 1.0f, 1.0f, 1.0f };
    const GLfloat LightPosition[] = { 0.0f, 0.0f, static_cast<GLfloat>(WindowDepth), 0.0f };

    //! material settings
    const GLfloat MatAmbient[]    = { 0.7f, 0.7f, 0.7f, 1.0f };
    const GLfloat MatDiffuse[]    = { 0.8f, 0.8f, 0.8f, 1.0f };
    const GLfloat MatSpecular[]   = { 1.0f, 1.0f, 1.0f, 1.0f };
    const GLfloat HighShininess[] = { 100.0f };

    //! angle step
    const double AngleStep = 5.0;

    //! material colors
    const float MaterialColorRed[]      = {1.0f, 0.0f, 0.0f, 1.0f};
    const float MaterialColorBlue[]     = {0.0f, 0.0f, 1.0f, 1.0f};
    const float MaterialColorGreen[]    = {0.0f, 1.0f, 0.0f, 1.0f};
    const float MaterialColorWhite[]    = {1.0f, 1.0f, 1.0f, 1.0f};

    const double Pi = boost::math::constants::pi<double>();

    const cv::Point3d BaseLine(0, 0, 1);

    inline const double to_degree(const double& radian)
    {
        return 180 * (radian / Pi);
    }
   
    const double Phi = (1 + std::sqrt(5.0)) / 2.0;
    const double Phi2 = 1 + Phi;

    // 4 viewpoints
    const cv::Point3d ViewPoints4Src[] = {
        cv::Point3d(-1, -1, -1), cv::Point3d(-1,  1, 1), cv::Point3d(1, -1, 1),cv::Point3d( 1, 1, -1)
    };
    const std::vector<cv::Point3d> ViewPoints4(ViewPoints4Src, ViewPoints4Src + 4);

    // 6 viewpoints
    const cv::Point3d ViewPoints6Src[] = {
        cv::Point3d(-1, 0, 0), cv::Point3d(0, -1, 0), cv::Point3d(0, 0, -1),
        cv::Point3d( 1, 0, 0), cv::Point3d(0,  1, 0), cv::Point3d(0, 0,  1),
    };
    const std::vector<cv::Point3d> ViewPoints6(ViewPoints6Src, ViewPoints6Src + 6);

    // 12 viewpoints
    const cv::Point3d ViewPoints12Src[] = {
        cv::Point3d(   0,   -1, -Phi), cv::Point3d(   0,   1, -Phi), cv::Point3d(  0, -1, Phi), cv::Point3d(  0,  1, Phi),
        cv::Point3d(-Phi,    0,   -1), cv::Point3d(-Phi,    0,   1), cv::Point3d(Phi,  0,  -1), cv::Point3d(Phi,  0,   1),
        cv::Point3d(  -1, -Phi,    0), cv::Point3d(   1, -Phi,   0), cv::Point3d( -1, Phi,  0), cv::Point3d(  1, Phi,  0),
    };
    const std::vector<cv::Point3d> ViewPoints12(ViewPoints12Src, ViewPoints12Src + 12);

    // 20 viewpoints
    const cv::Point3d ViewPoints20Src[] = {
        cv::Point3d(    0,   -1, -Phi2), cv::Point3d(    0,     1, -Phi2),  cv::Point3d(   0,    -1,  Phi2), cv::Point3d(   0,    1, Phi2),
        cv::Point3d(   -1, -Phi2,    0), cv::Point3d(    1, -Phi2,     0),  cv::Point3d(  -1,  Phi2,     0), cv::Point3d(   1, Phi2,    0),
        cv::Point3d(-Phi2,     0,   -1), cv::Point3d(-Phi2,     0,     1),  cv::Point3d(Phi2,     0,    -1), cv::Point3d(Phi2,    0,    1),
        cv::Point3d( -Phi,  -Phi, -Phi), cv::Point3d( -Phi,   -Phi,   Phi), cv::Point3d( -Phi,   Phi, -Phi), cv::Point3d(-Phi,  Phi,  Phi),
        cv::Point3d(  Phi,  -Phi, -Phi), cv::Point3d(  Phi,   -Phi,   Phi), cv::Point3d(  Phi,   Phi, -Phi), cv::Point3d( Phi,  Phi,  Phi),
    };
    const std::vector<cv::Point3d> ViewPoints20(ViewPoints20Src, ViewPoints20Src + 20);

    
}

const std::string Viewer::GeneratorMode_ = "generator";
const std::string Viewer::FreeMode_ = "free";
const std::string Viewer::DepthPhase_ = "depth";
const std::string Viewer::NormalPhase_ = "normal";

RangeImageGeneratorParameters Viewer::params_;

int Viewer::vertex_size_ = 0;
std::vector<double> Viewer::thetas_;
std::vector<double> Viewer::phis_;
std::vector<cv::Point2d> Viewer::angles_;
double Viewer::incremental_point_of_view_ = 0.0;
double Viewer::x_angle_ = 0.0;
double Viewer::y_angle_  = 0.0;
bool Viewer::extracts_depth_image_ = false;
double Viewer::translation_matrix_[16];
int Viewer::count_ = 0;
std::vector<cv::Point3f> Viewer::interleaved_array_;
std::vector<float> Viewer::depth_buffer_(WindowWidth * WindowHeight);
int Viewer::depth_image_index_ = 0;
cv::Point3i Viewer::SpaceSize_(WindowWidth, WindowHeight, WindowDepth);
std::vector<cv::Point3d> Viewer::rotation_axises_;
std::vector<double> Viewer::rotation_angles_;
const int CHANNEL_SIZE = 4;
std::vector<std::uint8_t> Viewer::color_buffer_(CHANNEL_SIZE * WindowWidth * WindowHeight);

void Viewer::set_params(const RangeImageGeneratorParameters& params)
{
    params_ = params;
}

namespace
{
    const cv::Point3f cast_to_float(const cv::Point3d* p)
    {
        return std::isnan(p->x) ? cv::Point3f(0, 0, 0) : cv::Point3f(p->x, p->y, p->z);
    }
    
    inline float convert_to_color(const double& p)
    {
        return std::isnan(p) ? 0.0f : static_cast<float>(p * 0.5 + 0.5);
    }
    
    const cv::Point3f convert_to_normal(const cv::Point3d* p)
    {
        return cv::Point3f(convert_to_color(p->x), convert_to_color(p->y), convert_to_color(p->z));
    }
    
    typedef const cv::Point3f (*Convert)(const cv::Point3d*);
    std::map<std::string, Convert> convert = {
        {Viewer::DepthPhase_, &cast_to_float},
        {Viewer::NormalPhase_, &convert_to_normal}
    };
}

void Viewer::create_interleaved_arrays(
    const std::vector<ObjectLoader::Triangle>&  triangles
) {
    interleaved_array_.clear();
    interleaved_array_.reserve(6 * triangles.size());
    boost::for_each(triangles, [&](const ObjectLoader::Triangle& triangle){
        const auto& n0 = triangle.normals_[0];
        const auto& n1 = triangle.normals_[1];
        const auto& n2 = triangle.normals_[2];
        
        const auto& v0 = triangle.vertices_[0];
        const auto& v1 = triangle.vertices_[1];
        const auto& v2 = triangle.vertices_[2];
        
        const auto m0 = convert[params_.phase_](n0);
        const auto m1 = convert[params_.phase_](n1);
        const auto m2 = convert[params_.phase_](n2);
        
        const auto p0 = cast_to_float(v0);
        const auto p1 = cast_to_float(v1);
        const auto p2 = cast_to_float(v2);
        
        interleaved_array_.push_back(std::move(m0));
        interleaved_array_.push_back(std::move(p0));
        interleaved_array_.push_back(std::move(m1));
        interleaved_array_.push_back(std::move(p1));
        interleaved_array_.push_back(std::move(m2));
        interleaved_array_.push_back(std::move(p2));
    });
    vertex_size_ = static_cast<int>(interleaved_array_.size() / 2);
}

namespace
{
    const std::vector<cv::Point3d>& get_directions(Viewer::ViewPointsMode mode)
    {
        switch ( mode ) {
        case Viewer::Four:
            return ViewPoints4;
        case Viewer::Six:
            return ViewPoints6;
        case Viewer::Twelve:
            return ViewPoints12;
        case Viewer::Twenty:
            return ViewPoints20;
        default:
            return ViewPoints4;
        }
    }
}

void Viewer::load_viewpoints_core(const std::vector<cv::Point3d>& directions)
{
    rotation_axises_.clear();
    rotation_angles_.clear();
    
    // the magnitude of BaseLine is 1.
    boost::for_each(directions, [&](const cv::Point3d& d){
        auto axis = BaseLine.cross(d);
        if (axis == cv::Point3d(0, 0, 0)) {
            axis = cv::Point3d(1, 0, 0);
        }
        rotation_axises_.push_back(std::move(axis));
        const auto angle = std::acos(BaseLine.dot(d) / std::sqrt(d.dot(d)));
        rotation_angles_.push_back(to_degree(angle));
    });
}

void Viewer::load_viewpoints(ViewPointsMode mode)
{
    const std::vector<cv::Point3d>& directions = get_directions(mode);
    load_viewpoints_core(directions);
}

namespace
{
    // test ok
    std::vector<cv::Point3d> get_dynamic_directions(int longitude_size, int latitude_size)
    {
        // longitude: theta
        // latitude: phi
        const auto theta_step = Pi / longitude_size;
        const auto phi_step = 2 * Pi / latitude_size;
        std::vector<cv::Point3d> directions {};
        directions.reserve(longitude_size * latitude_size);
        directions.emplace_back(0, 0, 1);
        for (auto i = 1; i < longitude_size; ++i )
        {
            const auto theta = theta_step * i;
            const auto s = std::sin(theta);
            const auto z = std::cos(theta);
            for (auto j = 0; j < latitude_size; ++j )
            {
                const auto phi = phi_step * j;
                const auto x = s * std::cos(phi);
                const auto y = s * std::sin(phi);
                directions.emplace_back(x, y, z);
            }
        }
        directions.emplace_back(0, 0, -1);
        return directions;
    }
}

// ido keido
void Viewer::load_dynamic_viewpoints(int longitude_size, int latitude_size)
{
    const auto directions = get_dynamic_directions(longitude_size, latitude_size);
    load_viewpoints_core(directions);
}

namespace 
{
    auto make_mesa_context() -> OSMesaContext
    {
#if OSMESA_MAJOR_VERSION * 100 + OSMESA_MINOR_VERSION >= 305
        /* specify Z, stencil, accum sizes */
        
        OSMesaContext ctx = OSMesaCreateContextExt(
            OSMESA_RGBA /* format */, 
            32          /* depth bits 0,16,24,32*/, 
            0           /* stencil bits 0,8*/, 
            0           /* accum bits 0,16*/, 
            NULL        /* share list */ 
        );
#else
        OSMesaContext ctx = OSMesaCreateContext( OSMESA_RGB, NULL );
#endif
        return ctx;
    }
}

void Viewer::execute_opengl(int argc, char* argv[])
{
    OSMesaContext ctx = make_mesa_context();
    if (!ctx) {
        throw std::runtime_error("OSMesaCreateContext failed!\n");
    }

    /*
     * At this point, color_buffer_ and depth_buffer_ have been already created.
     */

    /* Bind the buffer to the context and make it current */
    if (!OSMesaMakeCurrent(ctx, color_buffer_.data(), GL_UNSIGNED_BYTE, WindowWidth, WindowHeight )) {
        throw std::runtime_error("OSMesaMakeCurrent failed!\n");
    }
 
    glClearColor(1, 1, 1, 1);

    //
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    const double ar = static_cast<double>(SpaceSize_.x) / SpaceSize_.y;
    gluPerspective(FovY, ar, 1, 3 * SpaceSize_.z);
    gluLookAt(
            0.0, 0.0, 2 * SpaceSize_.z + incremental_point_of_view_, // point of view
            0.0, 0.0, 0, // point of center
            0.0, 1.0, 0.0  // up direction
    );

    //
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    
    if ( params_.phase_ == Viewer::DepthPhase_ ) {
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glEnable(GL_LIGHT0);
        glEnable(GL_NORMALIZE);
        glEnable(GL_COLOR_MATERIAL);
        glEnable(GL_LIGHTING);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);

        // light settings
        glLightfv(GL_LIGHT0, GL_AMBIENT,  LightAmbient);
        glLightfv(GL_LIGHT0, GL_DIFFUSE,  LightDiffuse);
        glLightfv(GL_LIGHT0, GL_SPECULAR, LightSpecular);
        glLightfv(GL_LIGHT0, GL_POSITION, LightPosition);
        
        // material settings
        glMaterialfv(GL_FRONT, GL_AMBIENT,   MatAmbient);
        glMaterialfv(GL_FRONT, GL_DIFFUSE,   MatDiffuse);
        glMaterialfv(GL_FRONT, GL_SPECULAR,  MatSpecular);
        glMaterialfv(GL_FRONT, GL_SHININESS, HighShininess);
    } else {
        glEnable(GL_DEPTH_TEST);
    }

    // reference: http://buaiso.blogspot.com/2013/11/opengl.html
    while (true) {
        Viewer::display();
    }
    
    /* destroy the context */
    OSMesaDestroyContext( ctx );
}

void Viewer::display()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    MatrixStack stack;

    set_translation_matrix();
        
    if ( !is_generator() ) { 
        glRotated(x_angle_, 1.0, 0.0, 0.0);
        glRotated(y_angle_, 0.0, 1.0, 0.0);
        draw_coordinate_axis(SpaceSize_.x/2);
    } else {
        const auto& p = rotation_axises_[count_]; 
        glRotated(rotation_angles_[count_], p.x, p.y, p.z);
        ++count_;
    }

    display_object(translation_matrix_);
        
    if ( is_generator() ) {
        if ( is_depth() ) {
            extract_depth_image();
        } else {
            extract_normal_image();
        }
        if ( count_ == static_cast<int>(rotation_axises_.size()) ) {
            exit(0);
        }
    }
    //glFlush();
}

void Viewer::set_translation_row(int index, double v0, double v1, double v2, double v3)
{
    const int i = index << 2;
    translation_matrix_[i]     = v0;
    translation_matrix_[i + 1] = v1;
    translation_matrix_[i + 2] = v2;
    translation_matrix_[i + 3] = v3;
}

void Viewer::set_translation_matrix()
{
    const double a = static_cast<double>(-SpaceSize_.x / 2);
    const double b = static_cast<double>(SpaceSize_.y / 2);
    const double c = incremental_point_of_view_;
    /*
            (x,y,z,w) is converted to (X,Y,Z,W) by the following matrix:
        
            X       1,  0,  0, a    x
            Y       0, -1,  0, b    y
            Z       0,  0, -1, c    z
            W       0,  0,  0, 1    1
                
            It should be noticed that the alignment of elements is different from one we expect.
        */
        
    set_translation_row(0, 1,  0,  0, 0);
    set_translation_row(1, 0, -1,  0, 0);
    set_translation_row(2, 0,  0, -1, 0);
    set_translation_row(3, a,  b,  c, 1);
}

void Viewer::draw_coordinate_axis(double length)
{
    const auto radius = 5;
    cylinger_along_x_axis(radius, length, 6, MaterialColorRed);
    cylinger_along_y_axis(radius, length, 6, MaterialColorGreen);
    cylinger_along_z_axis(radius, length, 6, MaterialColorBlue);
    origin(2, 6, 6, MaterialColorWhite);
}

void Viewer::cylinger_along_y_axis(double radius, double length, int num, const float color[])
{
    MatrixStack stack;
    glColor3d(color[0], color[1], color[2]);
    {
        GeometryDescriptor descriptor(GL_QUAD_STRIP);

        auto step = 2 * Pi / num;
        for ( auto i = 0; i <= num; ++i ) {
            const auto t = step * i;
            const auto cost = std::cos(t);
            const auto sint = std::sin(t);
            glNormal3d(cost, 0, sint);
            const auto rcost = radius * cost;
            const auto rsint = radius * sint;
            glVertex3d(rcost, -length, rsint);
            glVertex3d(rcost,  length, rsint);
        }
    }
    glTranslated(0, length, 0);
    glRotated(-90, 1, 0, 0);
}

void Viewer::cylinger_along_z_axis(double radius, double length, int num, const float color[])
{
    MatrixStack stack;
    glRotated(90, 1, 0, 0);
    cylinger_along_y_axis(radius, length, num, color);
}

void Viewer::cylinger_along_x_axis(double radius, double length, int num, const float color[])
{
    MatrixStack stack;
    glRotated(-90, 0, 0, 1);
    cylinger_along_y_axis(radius, length, num, color);
}

void Viewer::display_object(const double* matrix)
{
    MatrixStack stack;   
    glColor3d(0, 0, 1);
    glMultMatrixd(matrix);

    ClientStateCapability client_state_capability(GL_VERTEX_ARRAY);
    if ( params_.phase_ == Viewer::DepthPhase_ ) {
        glInterleavedArrays(GL_N3F_V3F, 0, &interleaved_array_[0]);
    } else {
        glInterleavedArrays(GL_C3F_V3F, 0, &interleaved_array_[0]);
    }
    glDrawArrays(GL_TRIANGLES, 0, static_cast<int>(vertex_size_));
}

namespace 
{
    auto convert_to_8UC3_image(const std::uint8_t *buffer, int width, int height, int channels) -> cv::Mat 
    {
        cv::Mat image(height, width, CV_8UC3);
        for (auto j = 0; j < height; ++j) {
            const auto wj = j * width;
            const auto dst = image.ptr<cv::Vec3b>(j);
            for (auto i = 0; i < width; ++i) {
                const auto index = (wj + i) * channels;
                const auto b = buffer[index + 2];
                const auto g = buffer[index + 1];
                const auto r = buffer[index];
                dst[i] = cv::Vec3b(r, g, b); 
            }
        }
        return image;
    }

    auto convert_to_8UC1_image(std::vector<float>& depth_buffer, int width, int height) -> cv::Mat 
    {
        auto pair = boost::minmax_element(depth_buffer.begin(), depth_buffer.end());
        const auto min = *pair.first;
        const auto max = *pair.second;
        
        const auto delta = max - min;
        const auto alpha = 255 / delta;
        const auto beta = -alpha * min;
        cv::Mat tmp(height, width, CV_32FC1, depth_buffer.data());
        cv::Mat depth_image;
        
        tmp.convertTo(depth_image, CV_8UC1, alpha, beta);
        return depth_image;
    }
}

void Viewer::extract_normal_image()
{
    glReadBuffer(GL_FRONT);
    glReadPixels(
        0,              // left position (x)
        0,              // bottom position (y)
        SpaceSize_.x,   // width
        SpaceSize_.y,   // height
        GL_RGBA,
        GL_UNSIGNED_BYTE,
        color_buffer_.data()
    );

    const auto image = convert_to_8UC3_image(color_buffer_.data(), SpaceSize_.x, SpaceSize_.y, CHANNEL_SIZE);
    const auto filename = (boost::format(params_.output_.path_ + "/normal_image_%04d.jpg") %depth_image_index_).str();
    cv::imwrite(filename, image);
    ++depth_image_index_;
}

void Viewer::extract_depth_image()
{
    glReadBuffer(GL_FRONT);
    glReadPixels(0, 0, SpaceSize_.x, SpaceSize_.y, GL_DEPTH_COMPONENT, GL_FLOAT, depth_buffer_.data());

    const auto depth_image = convert_to_8UC1_image(depth_buffer_, SpaceSize_.x, SpaceSize_.y);
    const auto filename = (boost::format(params_.output_.path_ + "/depth_image_%04d.jpg") %depth_image_index_).str();
    cv::imwrite(filename, depth_image);
    ++depth_image_index_;
}

void Viewer::origin(double radius, double slices, double stacks, const float color[])
{
    glColor3d(color[0], color[1], color[2]);
}


#if(UNIT_TEST)
#define BOOST_TEST_DYN_LINK
#include <boost/test/unit_test.hpp>
#include <boost/range/adaptor/transformed.hpp>
#include <boost/range/iterator_range.hpp>
#include <boost/range/algorithm/copy.hpp>

namespace
{
    constexpr double EPSILON = 1.0e-06;
    
    void test_get_dynamic_directions()
    {
        auto longitude_size = 3;
        auto latitude_size = 2;
        auto directions = get_dynamic_directions(longitude_size, latitude_size);
        BOOST_CHECK(directions.size() == 6);
        auto answers = std::vector<cv::Point3d> {
            {                0, 0,  1},
            { std::sqrt(3) / 2, 0,  1 / 2.0},
            {-std::sqrt(3) / 2, 0,  1 / 2.0},
            { std::sqrt(3) / 2, 0, -1 / 2.0},
            {-std::sqrt(3) / 2, 0, -1 / 2.0},
            {                0, 0, -1},
        };
        for (std::size_t i = 0; i < directions.size(); ++i )
        {
            const auto& d = directions[i];
            const auto& a = answers[i];
            BOOST_CHECK(std::abs(d.x - a.x) < EPSILON);
            BOOST_CHECK(std::abs(d.y - a.y) < EPSILON);
            BOOST_CHECK(std::abs(d.z - a.z) < EPSILON);
        }
        answers = std::vector<cv::Point3d> {
            { 0.0, 0,  1},
            { 1.0, 0,  0},
            {-1.0, 0,  0},
            { 0.0, 0, -1},
        };
        longitude_size = 2;
        directions = get_dynamic_directions(longitude_size, latitude_size);
        BOOST_CHECK(directions.size() == 4);
        for (std::size_t i = 0; i < directions.size(); ++i )
        {
            const auto& d = directions[i];
            const auto& a = answers[i];
            BOOST_CHECK(std::abs(d.x - a.x) < EPSILON);
            BOOST_CHECK(std::abs(d.y - a.y) < EPSILON);
            BOOST_CHECK(std::abs(d.z - a.z) < EPSILON);
        }
    }
    

    //void make_buffer()
    //{
    //    auto value = 0.0;
    //    std::fill(Viewer::depth_buffer_.begin(), Viewer::depth_buffer_.end(), value);
    //    auto w = 400;
    //    auto h = 400;
    //    auto t = w * h;
    //    auto alpha = 1.0 / t;
    //    for ( auto j = 0; j < h; ++j ) {
    //        auto k = j * w;
    //        for ( auto i = 0; i < w; ++i ) {
    //            auto p = alpha * (k + i);
    //            if (p > 1.0) {
    //                p = 1.0;
    //            }
    //            if (p < 0) {
    //                p = 0.0;
    //            }
    //            Viewer::depth_buffer_[k + i] = p;
    //        }
    //    }
    //}
    
    //void test_convert_to_24UC3_image_3()
    //{
    //    make_buffer();
    //    auto image = Viewer::convert_to_24UC3_image();
    //    auto path = std::string{"/Users/kumada/Data/modelnet/outputs/rgb.jpg"};
    //    cv::imwrite(path, image);
    //    
    //    std::vector<cv::Mat> planes;
    //    cv::split(image, planes);
    //    BOOST_CHECK(0 == static_cast<int>(planes[0].at<cv::uint8_t>(0, 0)));
    //    BOOST_CHECK(0 == static_cast<int>(planes[1].at<cv::uint8_t>(0, 0)));
    //    BOOST_CHECK(255 == static_cast<int>(planes[2].at<cv::uint8_t>(0, 0)));

    //    BOOST_CHECK(255 == static_cast<int>(planes[0].at<cv::uint8_t>(399, 399)));
    //    BOOST_CHECK(0 == static_cast<int>(planes[1].at<cv::uint8_t>(399, 399)));
    //    BOOST_CHECK(0 == static_cast<int>(planes[2].at<cv::uint8_t>(399, 399)));

    //}

}
BOOST_AUTO_TEST_CASE(TEST_Viewer)
{
    std::cout << "Viewer\n";
    test_get_dynamic_directions();
    //test_convert_to_24UC3_image_3();
}
#endif // UNIT_TEST
