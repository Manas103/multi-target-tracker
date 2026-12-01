#pragma once

#include "fusion/types.hpp"

namespace fusion {

constexpr double kEarthRadiusM = 6371000.0;

// Equirectangular local tangent-plane projection, not a geodesic one.
// Accurate enough over the 20 km scenario areas used here; not meant for
// anything larger.
LatLon local_xy_to_latlon(const GeoRef& ref, double x, double y);
void latlon_to_local_xy(const GeoRef& ref, double lat_deg, double lon_deg, double& x, double& y);

} // namespace fusion
