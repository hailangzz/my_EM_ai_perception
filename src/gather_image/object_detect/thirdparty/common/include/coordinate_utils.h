/************************************************
Copyright(C), 2020, PerceptIn
**************************************************/

// this file is from PIVIO

#pragma once

#include <LocalCartesian.hpp>
#include <UTMUPS.hpp>

#include <math_utils.h>

inline double BaselineHeadingToYawRadius(const double& baseline_heading) {
  return degree2radians(heading2yaw(baseline_heading));
}

inline double YawRadiusToBaselineHeading(const double& yaw_radians_gpsbody_u) {
  return yaw2heading(radians2degree(yaw_radians_gpsbody_u));
}

inline double RgpsantennautmToAntennaHeading(const Eigen::Matrix3d& R_gpsbody_u_vio) {
  double yaw_radians_gpsbody_u_vio = rotationToYawRadians(R_gpsbody_u_vio);
  return YawRadiusToBaselineHeading(yaw_radians_gpsbody_u_vio);
}

class CoordinateUtils {
 public:
  bool LatLonAltToENU(double latitude, double longitude, double altitude, double* xyz) {
    if (std::isnan(latitude) || std::isnan(longitude) || std::isnan(altitude)) {
      LOG(ERROR) << "GPS2XYZ NAN value "
                 << " latitude=" << latitude << " longitude=" << longitude << " altitude=" << altitude;
      return false;
    }

    if (!initGPS) {
      geoConverter.Reset(latitude, longitude, altitude);
      initGPS = true;
    }
    geoConverter.Forward(latitude, longitude, altitude, xyz[0], xyz[1], xyz[2]);

//    std::cout << "gps x: " << xyz[0] << " y: " << xyz[1] << " z: " << xyz[2] << std::endl;

    return true;
    // printf("la: %f lo: %f al: %f\n", latitude, longitude, altitude);
  }

  bool ENUToLatLonAlt(const double& ENU_x, const double& ENU_y, const double& ENU_z, double& latitude,
                      double& longitude, double& altitude) {
    if (!initGPS) {
      LOG(ERROR) << "GPS not init!!";
      return false;
    }
    geoConverter.Reverse(ENU_x, ENU_y, ENU_z, latitude, longitude, altitude);
    return true;
  }

  bool LatLonToUTM(const double& latitude, const double& longitude, double& utm_x, double& utm_y) {
    int utm_zone;
    bool utm_northp;
    GeographicLib::UTMUPS::Forward(latitude, longitude, utm_zone, utm_northp, utm_x, utm_y);
    return true;
  }

  bool UTMToLatLon(const int& zone, const bool& northp, const double& utm_x, const double& utm_y, double& latitude,
                   double& longitude) {
    GeographicLib::UTMUPS::Reverse(zone, northp, utm_x, utm_y, latitude, longitude);
    return true;
  }

  bool ENUToUTM(const double& ENU_x, const double& ENU_y, const double& ENU_z, double& utm_x, double& utm_y) {
    double latitude, longitude, altitude;
    bool res = ENUToLatLonAlt(ENU_x, ENU_y, ENU_z, latitude, longitude, altitude);
    if (false == res) {
      return false;
    }
    LatLonToUTM(latitude, longitude, utm_x, utm_y);
    return true;
  }

  bool IsInit() { return initGPS; }

 private:
  bool initGPS = false;
  GeographicLib::LocalCartesian geoConverter;
};