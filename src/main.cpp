#if(!UNIT_TEST)
#include <boost/program_options.hpp>
#include <iostream>
#include "RangeImageGeneratorParameters.h"
#include "common.h"
#include "Viewer.h"
#include <optional>
#include "ObjectLoader.h"
#include <boost/filesystem.hpp>

namespace po = boost::program_options;
namespace fs = boost::filesystem;

namespace
{
    const std::string GeneratorMode = "generator";
    const std::string DepthPhase = "depth";

    auto parse_arguments() -> po::options_description;
    auto make_params(
        const po::options_description& desc, 
        po::variables_map& vm) 
    -> std::optional<RangeImageGeneratorParameters>;
    auto load_3d_object(const RangeImageGeneratorParameters&) -> std::unique_ptr<ObjectLoader>; 
    auto select_mode(const RangeImageGeneratorParameters& params, po::variables_map& vm) -> void;
    auto convert_mode(int v) -> Viewer::ViewPointsMode;
}
    
int main(int argc, char* argv[]) 
{
    try {
        auto desc = parse_arguments();
        po::variables_map vm;
        po::store(parse_command_line(argc, argv, desc), vm);
        po::notify(vm);

        if ( vm.empty() || vm.count("help") ) {
            std::cout << desc << "\n";
            return 1;
        }

        auto is_ok = make_params(desc, vm);
        if (!is_ok) {
            std::cout << "input must be a file path\n";
            return 1;
        }
        auto params = is_ok.value();

        // set the output path
        fs::path dir(vm["output"].as<std::string>());
        fs::create_directories(dir);
        common::set_path_info(vm, "output", params.output_);
        if ( !params.output_.is_directory_ ) {
            std::cout << "output must be directories path\n";
            return 1;
        }
        
        Viewer::set_params(params);
        
        // load 3d object
        auto loader = load_3d_object(params);        
           
        // create interleaved arrays to accelerate the drawing speed
        Viewer::create_interleaved_arrays(loader->get_triangles());
        
        select_mode(params, vm);
      
        Viewer::execute_opengl(argc, argv);

    } catch (const std::exception& error) {
        std::cout << error.what() << std::endl;
    }
    return 0;
}

namespace
{
    auto convert_mode(int v) -> Viewer::ViewPointsMode 
    {
        switch ( v ) {
        case 4:
            return Viewer::Four;
        case 6:
            return Viewer::Six;
        case 12:
            return Viewer::Twelve;
        case 20:
            return Viewer::Twenty;
        default:
            return Viewer::Four;
        }
    }
 
    auto select_mode(const RangeImageGeneratorParameters& params, po::variables_map& vm) -> void 
    {
        if ( params.mode_ == Viewer::GeneratorMode_ ) {
            const auto viewpoints = common::extract_parameter<int>("viewpoints", "invalid viewpoints", vm);
            Viewer::load_viewpoints(convert_mode(viewpoints));
        } else if ( params.mode_ == Viewer::FreeMode_ ) {
            // longitude, latitude(ido keido)
            const auto longitude_size = common::extract_parameter<int>("longitude_size", "invalid size", vm);
            const auto latitude_size = common::extract_parameter<int>("latitude_size", "invalid size", vm);
            Viewer::load_dynamic_viewpoints(longitude_size, latitude_size);
            std::cout << "the number of viewpoints: " << (longitude_size - 1) * latitude_size + 2 << std::endl;
        }
    }

    auto load_3d_object(const RangeImageGeneratorParameters& params) -> std::unique_ptr<ObjectLoader> 
    {
        auto loader = std::make_unique<ObjectLoader>();
        {
            // load stl object from a file
            loader->read_from_file(params.input_.path_, params.number_);
            
            if (params.scale_ == "on")
            {
                // scale it to the appropriate size
                loader->scale_scene(Viewer::SpaceSize_.x * params.scale_value_);
            }
            
            // create triangles for calculating centroid
            loader->create_triangles();
            
            // move it to the center of the view
            //TODO: z is 0
            cv::Point3d center(Viewer::SpaceSize_.x / 2, Viewer::SpaceSize_.y / 2, 0);
            loader->move_to_center(center);
            
            // create triangles again, because vertices are moved.
            loader->create_triangles();
        }

        return loader;
    }

    auto parse_arguments() -> po::options_description 
    {
        po::options_description desc("allowed options");
        desc.add_options()
            ("help", "produce help message")
            ("input", po::value<std::string>(), "set a path to an input file")
            ("output", po::value<std::string>(), "set a directory path for range images")
            ("mode", po::value<std::string>()->default_value(GeneratorMode), "set a mode, generator, or free")
            ("phase", po::value<std::string>()->default_value(DepthPhase), "set a phase, depth or normal")
            ("scale", po::value<std::string>()->default_value("on"), "set on or off")
            ("scale_value", po::value<double>()->default_value(0.95), "set a scale number")
            ("number", po::value<double>()->default_value(10.0), "set the number of points used for normal estimation")
            ("viewpoints", po::value<int>(), "if mode is generator, set viewpoints, 4, 6, 12, 20")
            ("longitude_size", po::value<int>(), "if mode is free, set a longitude size(arbitrary natural number)")
            ("latitude_size", po::value<int>(), "if mode is free, set a latitude size(arbitrary natural number)")
        ;
        return desc;
    }

    auto make_params(
        const po::options_description& desc, 
        po::variables_map& vm) 
    -> std::optional<RangeImageGeneratorParameters>
    {
        // set the input path
        RangeImageGeneratorParameters params;
        common::set_path_info(vm, "input", params.input_);
        if ( params.input_.is_directory_ )
        {
            return std::nullopt;
        }

        std::cout << "input: " << params.input_.path_ << std::endl;
        
        params.mode_ = common::extract_parameter<std::string>("mode", "invalid mode", vm);
        std::cout << "mode: " << params.mode_ << std::endl;

        params.phase_ = common::extract_parameter<std::string>("phase", "invalid phase", vm);
        std::cout << "phase: " << params.phase_ << std::endl;

        params.number_ = common::extract_parameter<double>("number", "invalid number", vm);
        std::cout << "number: " << params.number_ << std::endl;

        params.scale_ = common::extract_parameter<std::string>("scale", "invalid scale", vm);
        std::cout << "scale: " << params.scale_ << std::endl;

        params.scale_value_ = common::extract_parameter<double>("scale_value", "invalid scale value", vm);
        std::cout << "scale_value: " << params.scale_value_ << std::endl;
        return params;
    }
}

#else // UNIT_TEST
#define BOOST_TEST_MAIN
#define BOOST_TEST_DYN_LINK
#include <boost/test/unit_test.hpp>
#include <iostream>
BOOST_AUTO_TEST_CASE(TEST_main)
{
    std::cout << "main\n";
}

#endif // UNIT_TEST
