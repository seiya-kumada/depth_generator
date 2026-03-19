#ifndef Common_INCLUDE_H
#define Common_INCLUDE_H

#include <boost/program_options.hpp>
#include <boost/filesystem.hpp>
#include <boost/format.hpp>
#include <pcl/point_types.h>
#include <pcl/pcl_base.h>

namespace common
{
    /*!
        @brief extract a parameter from "vm" 
        @param[in] name          parameter name to extract
        @param[in] error_message error message in case of failure
        @param[in] vm            argument container
     */
    template<typename T>
    inline const T extract_parameter(
        const std::string&                    name,
        const std::string&                    error_message,
        const boost::program_options::variables_map& vm
    ) {
        if ( vm.count(name) ) {
                return vm[name].as<T>();
        } else {
                throw std::runtime_error(error_message);
        }
    }

    int get_label(const std::string& filename);

    struct PathInfo
    {
        std::string path_;
        bool        is_directory_;
    };

    template<typename T>
    inline void set_params(
        boost::program_options::variables_map&  vm, 
        const std::string&                      name, 
        T&                                      param
    ) {
        param = vm[name].as<T>();
    }

    inline void set_path_info(
        boost::program_options::variables_map&  vm, 
        const std::string&                      name,
        PathInfo&                               info
    ) {
        namespace fs = boost::filesystem;
        const std::string path = vm[name].as<std::string>();
        info.path_ = path;
        if ( boost::filesystem::is_directory(path) ) {
                info.is_directory_ = true;
                std::cout << boost::format("\"%1%\" is a directory path.\n") %name;
        } else if ( boost::filesystem::is_regular(path) ) {
                info.is_directory_ = false;
                std::cout << boost::format("\"%1%\" is a file path.\n") %name;
        } else {
                throw std::invalid_argument((boost::format("\"%1%\" is invalid.") %name).str());
        }
    }

    double compute_cloud_resolution(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr &cloud);
//    void view_cloud(
//        const boost::shared_ptr<pcl::PointCloud<pcl::PointXYZ>>&    cloud,
//        const boost::shared_ptr<pcl::PointCloud<pcl::Normal>>&      normals);
}

#endif // Common_INCLUDE_H
